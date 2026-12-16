"""Per-workspace collection receipts, independent of the recent route history."""
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import tempfile
import threading
import time

from bridge.task_collection import collection_page, collection_path
from m20.navigation_disconnect import identity


_TERMINAL = {'completed', 'cancelled', 'failed', 'interrupted'}
_ACTIVE = {'running', 'cancelling'}
_STATES = _TERMINAL | _ACTIVE | {'paused', 'recovered'}


def _timestamp(value):
    if type(value) in (int, float) and math.isfinite(value) and value >= 0:
        return value
    return None


def _owner(run):
    """A local file and an onboard job never stand in for one another."""
    run_id = identity(run.get('id'))
    if run.get('local') is True and 'robot' not in run:
        return dict(run_id=run_id, local=True)
    robot = run.get('robot')
    if run.get('local', False) is False and isinstance(robot, str) and re.fullmatch('[0-9a-f]{64}', robot):
        return dict(run_id=run_id, local=False, robot=robot)
    raise ValueError('采集任务归属无效')


def _belongs(row, robot_identity):
    return row['local'] or bool(isinstance(robot_identity, str) and robot_identity and
                                row['robot'] == hashlib.sha256(robot_identity.encode()).hexdigest())


def _count(value):
    return value if type(value) is int and value >= 0 else 0


def _receipt(nav, previous=None):
    owner = _owner(nav['collection_run'])
    old = previous or {}
    status = 'failed' if nav.get('collection_start_failed') else nav.get('status', 'interrupted')
    if status not in _STATES:
        raise ValueError('采集任务状态无效')
    summaries = nav.get('collection') or []
    started = _timestamp(nav.get('started')) or old.get('started') or time.time()
    ended = _timestamp(nav.get('ended'))
    if status in _TERMINAL:
        ended = ended or old.get('ended') or time.time()
    reason = (nav.get('error') or nav.get('warning') or nav.get('message') or nav.get('stop_reason')
              or next((r.get('error') for r in summaries if r.get('error')), ''))
    name = (nav.get('route') or {}).get('name') or old.get('name') or '沿途采集'
    row = dict(owner, name=str(name)[:80], status=status, started=started, ended=ended,
               reason=str(reason or '')[:240] if status not in _ACTIVE or nav.get('error') else '')
    for key in ('samples', 'failures'):
        # A sparse status reply or a late terminal transition must not reset totals.
        row[key] = max(_count(old.get(key)), sum(_count(item.get(key)) for item in summaries))
    return row


class CollectionIndex:
    """Only a compact receipt crosses the control lock. Disk work runs independently."""
    def __init__(self, data, history=()):
        self.data = Path(data)
        self.root = self.data/'task-collections'
        self._lock = threading.Lock()
        self._rows = {}
        self._pending = {}
        self._worker = None
        self._retry_at = 0.
        self._warning = ''
        self._load(history)

    def _load(self, history):
        # No message bodies, old link credentials, or saved file paths enter the index.
        files = []
        try:
            if self.root.is_dir() and not self.root.is_symlink():
                files = list(self.root.iterdir())
        except OSError:
            self._warning = '采集目录暂时无法读取'
        for path in files:
            if path.suffix != '.json':
                continue
            try:
                key = identity(path.stem)
                if path.is_symlink() or not path.is_file() or path.stat().st_size > 8192:
                    continue
                saved = json.loads(path.read_text(encoding='utf-8'))
                if saved.get('run_id') != key or saved.get('status') not in _STATES:
                    continue
                owner = _owner(dict(saved, id=key))
                row = dict(owner, name=str(saved.get('name') or '沿途采集')[:80],
                           status=saved['status'], reason=str(saved.get('reason') or '')[:240],
                           started=_timestamp(saved.get('started')), ended=_timestamp(saved.get('ended')),
                           samples=_count(saved.get('samples')), failures=_count(saved.get('failures')))
                if row['status'] in _ACTIVE:
                    row.update(status='interrupted',reason='上次采集结束状态未确认，已保留已有记录')
                self._rows[key] = row
            except (OSError, ValueError, TypeError, AttributeError, OverflowError):
                continue
        for nav in history:
            if not isinstance(nav, dict) or not isinstance(nav.get('collection_run'), dict):
                continue
            try:
                key = identity(nav['collection_run'].get('id'))
                if key not in self._rows:
                    self._rows[key] = self._pending[key] = _receipt(nav)
            except (ValueError, TypeError, AttributeError, OverflowError, KeyError):
                continue
        # Older cancelled tasks have no history or receipt. Their run ID is
        # the strict local JSONL basename. Do not reinterpret remote IDs.
        for path in files:
            if path.suffix != '.jsonl':
                continue
            try:
                key = identity(path.stem)
                if key in self._rows or path.is_symlink() or not path.is_file():
                    continue
                stat = path.stat()
                self._rows[key] = dict(run_id=key,local=True,name='本机采集记录',status='recovered',
                                       started=None,ended=None,updated=stat.st_mtime,reason='已找回本机采集文件',
                                       samples=None if stat.st_size else 0,failures=None if stat.st_size else 0)
            except (ValueError, OSError):
                continue
        with self._lock:
            self._schedule()

    def record(self, nav):
        """Called on the control tick. No file access, no waiting on writer I/O."""
        run = nav.get('collection_run') if isinstance(nav,dict) else None
        if not isinstance(run,dict):
            return False
        try:
            key = identity(run.get('id'))
            with self._lock:
                previous = self._rows.get(key)
                row = _receipt(nav, previous)
                if previous and (row['local'] != previous['local'] or row.get('robot') != previous.get('robot')):
                    return False
                if previous and previous['status'] in ('cancelled','failed','completed') and row['status'] in _ACTIVE:
                    return False
                if previous != row:
                    self._rows[key] = self._pending[key] = row
                self._schedule()
                return True
        except (ValueError, TypeError, AttributeError, OverflowError, KeyError):
            return False

    def _schedule(self):
        if self._worker is not None or not self._pending or time.monotonic() < self._retry_at:
            return
        try:
            self._worker = threading.Thread(target=self._drain,daemon=True,name='collection-index')
            self._worker.start()
        except (RuntimeError,OSError):
            self._worker = None
            self._retry_at = time.monotonic()+1.
            self._warning = '采集索引暂时无法保存，已保留本机记录'

    def _write(self, row):
        if self.root.is_symlink():
            raise ValueError('采集目录路径异常')
        self.root.mkdir(mode=0o700,parents=True,exist_ok=True)
        target = self.root/(row['run_id']+'.json')
        if target.is_symlink():
            raise ValueError('采集索引路径异常')
        temp = None
        try:
            with tempfile.NamedTemporaryFile(dir=self.root, mode='w',encoding='utf-8',delete=False) as handle:
                temp = Path(handle.name)
                json.dump(row,handle,ensure_ascii=False,allow_nan=False)
                handle.flush()
                os.fsync(handle.fileno())
            temp.replace(target)
        finally:
            if temp is not None:
                temp.unlink(missing_ok=True)

    def _drain(self):
        while True:
            with self._lock:
                if not self._pending:
                    self._worker = None
                    self._warning = ''
                    return
                key = next(iter(self._pending))
                row = self._pending.pop(key)
            try:
                self._write(row)
            except (ValueError,OSError,TypeError,RuntimeError):
                with self._lock:
                    # Prefer a newer terminal receipt to this stale snapshot.
                    self._pending.setdefault(key,row)
                    self._warning = '采集索引暂时无法保存，已保留本机记录'
                    self._retry_at = time.monotonic()+1.
                    self._worker = None
                return

    def close(self):
        """Flush on orderly shutdown only. Never call from the stop path."""
        with self._lock:
            self._retry_at = 0.
            self._schedule()
            worker = self._worker
        if worker:
            worker.join(timeout=3.)

    def _lookup(self, run_id):
        key = identity(run_id)
        with self._lock:
            row = self._rows.get(key)
        if not row:
            raise ValueError('采集任务记录不存在')
        return row

    def resolve(self, run_id, robot_identity=None):
        row = self._lookup(run_id)
        if not _belongs(row, robot_identity):
            raise ValueError('请连接执行该任务的机器人以读取采集记录')
        return dict(id=run_id,local=True) if row['local'] else dict(id=run_id,robot=row['robot'])

    def _check_local(self, row):
        path = collection_path(self.data,row['run_id'])
        if not row['local'] or self.root.is_symlink():
            raise ValueError('采集记录路径或任务归属异常')
        # Determine presence and file type in one filesystem snapshot. The
        # first sample can create the file between is_file() and exists().
        try:
            mode=path.lstat().st_mode
        except FileNotFoundError:
            if row.get('samples') or row.get('failures') or row.get('status')=='recovered':
                raise ValueError('本机采集记录文件已不可用') from None
        except OSError:
            raise ValueError('本机采集记录文件已不可用') from None
        else:
            if not stat.S_ISREG(mode):
                raise ValueError('采集记录路径或任务归属异常')
        return path

    def local_page(self, run_id, offset=0):
        row = self._lookup(run_id)
        self._check_local(row)
        return collection_page(self.data,run_id,offset)

    def page(self, limit=50, offset=0, *, robot_identity=None):
        if type(limit) is not int or not 1<=limit<=100 or type(offset) is not int or offset<0:
            raise ValueError('采集列表分页范围无效')
        with self._lock:
            entries = list(self._rows.values())
            warning = self._warning
        entries.sort(key=lambda r:(r.get('started') or r.get('updated') or 0,r['run_id']),reverse=True)
        rows=[]
        for item in entries[offset:offset+limit]:
            row = {k:v for k,v in item.items() if k!='robot'}
            row['available'] = _belongs(item,robot_identity)
            if item['local']:
                try:
                    path = self._check_local(item)
                    if not row['samples'] and not row['failures'] and path.is_file() and path.stat().st_size:
                        row['samples'] = row['failures'] = None
                except (ValueError,OSError):
                    row['available'] = False
                    row['reason'] = '本机采集文件不可用'
            rows.append(row)
        result = dict(ok=True,rows=rows,next_offset=offset+len(rows) if offset+len(rows)<len(entries) else None)
        if warning:
            result['warning']=warning
        return result
