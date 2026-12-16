"""Read-only camera sampling for patrols using native or desktop navigation."""
import time
import uuid

from bridge.task_collection import CollectionCancelled, RouteCollection
from m20.patrol_actions import StationActions
from m20.platform_core import age_of
from m20.task_collectors import requires_gos_collection


class SharedPeopleSampler:
    def __init__(self, cameras, aos, spec):
        self.actions = StationActions(aos)
        self.feed = cameras.get(spec['camera'])
        self.sequence = -1
        self.feed.subscribe()

    def sample(self, cancelled):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            if cancelled():
                raise CollectionCancelled
            packet = self.feed.read_raw_stamped(self.sequence, .2)
            if packet is None:
                continue
            stamp, frame, captured_at = packet
            self.sequence = stamp.sequence
            try:
                people = self.actions.count_people(frame, size=416)
            except Exception:
                return dict(sampled_at=captured_at, error='电脑端人数识别模型或运行环境未就绪')
            if cancelled():
                raise CollectionCancelled
            if stamp.current(1.):
                return dict(sampled_at=captured_at, values={'people': people})
        return dict(sampled_at=time.time(), error=self.feed.status().get('quality_error') or '暂未取得新鲜相机画面')

    def close(self):
        self.feed.unsubscribe()

def count_at_station(cameras, aos, camera, cancelled):
    sampler=SharedPeopleSampler(cameras,aos,dict(camera=camera))
    samples=[]
    try:
        for _ in range(3):
            sample=sampler.sample(cancelled)
            if sample.get('error'):raise ValueError(sample['error'])
            samples.append(sample['values']['people'])
        return dict(camera=camera,pan='none',samples=samples,people=max(samples),sampled_at=time.time())
    finally:
        sampler.close()


class DesktopPatrolCounts:
    def __init__(self, app):
        self.app = app
        self.runtime = None
        self.owner = None
        self.link = None
        self.run_id = None

    def _owns(self, nav):
        run=nav.get('collection_run')
        return isinstance(run,dict) and run.get('local') is True and run.get('id')==self.run_id

    def _running(self, nav):
        if (self.app.demo or self.app.done or not self.app.link
                or nav.get('status') != 'running' or nav.get('executor') == 'gos'
                or age_of(self.app.link.record(1002, 6)) >= 2):
            return False
        if nav.get('engine') == 'resident':
            return nav.get('phase') in ('resident_forward', 'resident_returning')
        return nav.get('execution_state') not in ('preparing', 'starting')

    def _context(self, run_id):
        with self.app.lock:
            nav = self.app.nav
            if (self.app.link is self.link and self.run_id == run_id and self._owns(nav)
                    and self._running(nav)):
                return dict(index=nav.get('index', 0))
            return None

    def _record(self, nav):
        index = getattr(self.app, 'collection_index', None)
        return index is None or index.record(nav)

    def tick(self):
        nav = self.app.nav
        if self.runtime:
            if self.app.link is self.link and self._owns(nav):
                self.owner = nav
                if nav.get('status') in ('running', 'paused', 'cancelling'):
                    nav['collection'] = self.runtime.snapshot()
                    self._record(nav)
                    return
                self.finish(nav)
                return
            self.finish()
        specs = (nav.get('route') or {}).get('options', {}).get('collectors', [])
        if not specs or requires_gos_collection(specs) or not self._running(nav):
            return
        if nav.get('collection_start_failed'):
            return
        previous = nav.get('collection_run')
        if not isinstance(previous,dict) or previous.get('local') is not True:
            previous={}
        if previous:
            try:
                self.app.collection_index.resolve(previous.get('id'))
            except (AttributeError,ValueError):
                previous={}
        run_id = previous.get('id') or uuid.uuid4().hex
        nav['collection_run'] = dict(id=run_id, local=True)
        if not self._record(nav):
            # Never append to a closed or foreign run, even if an old
            # navigation snapshot carried its ID into this execution.
            previous={}
            run_id=uuid.uuid4().hex
            nav['collection_run']=dict(id=run_id,local=True)
            self._record(nav)
        self.link, self.owner, self.run_id = self.app.link, nav, run_id
        try:
            self.runtime = RouteCollection(
                self.app.store.path.parent, run_id, self.link.ip, specs,
                lambda: self._context(run_id),
                worker_factory=lambda data, aos, spec: SharedPeopleSampler(self.app.cameras, aos, spec),
            )
            for row in nav.get('collection', []):
                kind = row.get('spec', {}).get('kind')
                if previous.get('local') is True and kind in self.runtime.status:
                    self.runtime.status[kind].update(row, state='waiting')
            nav['collection'] = self.runtime.snapshot()
            self.runtime.start()
        except (OSError, RuntimeError, ValueError):
            if self.runtime:
                self.runtime.stop()
            self.runtime = self.owner = self.link = self.run_id = None
            message = '沿途采集未能启动'
            nav.update(collection_start_failed=True,collection=[
                dict(spec=spec,samples=0,failures=0,state='error',error=message) for spec in specs])
            self._record(dict(nav,status='failed',error=message))

    def finish(self, nav=None):
        if self.runtime and (nav is None or self._owns(nav)):
            self.runtime.stop()
            target = nav if nav is not None else self.owner
            if not self._owns(target):
                target=dict(target,collection_run=dict(id=self.run_id,local=True))
            target['collection'] = self.runtime.snapshot()
            if nav is None and target.get('status') in ('running','cancelling'):
                self._record(dict(target,status='interrupted',error='采集连接已结束，已有记录保留'))
            else:
                self._record(target)
            self.runtime = self.owner = self.link = self.run_id = None
