"""Temporary workspaces and fake samplers only. No devices, cameras, or transports."""
import hashlib
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from bridge.task_collection import collection_page, collection_path, RouteCollection
from m20.collection_index import CollectionIndex
from m20.platform_core import Store
from m20_platform import Platform
from test_platform import FakeLink


def receipt(number, status='cancelled', robot=None, samples=0):
    run = dict(id='%032x'%number)
    if robot is None:
        run['local'] = True
    else:
        run['robot'] = hashlib.sha256(robot.encode()).hexdigest()
    return dict(collection_run=run,status=status,started=float(number),route=dict(name='route-%s'%number),
                collection=[dict(samples=samples,failures=0)],message='partial' if status=='cancelled' else '')


class CollectionIndexTests(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.data=Path(folder.name)

    def index(self,history=()):
        index=CollectionIndex(self.data,history)
        self.addCleanup(index.close)
        return index

    def log(self,number,count=1):
        path=collection_path(self.data,'%032x'%number)
        path.parent.mkdir(exist_ok=True)
        with path.open('w',encoding='utf-8') as output:
            for i in range(count):
                output.write(json.dumps(dict(kind='people_count',values=dict(people=i),sampled_at=100+i))+'\n')
        return path

    def test_unindexed_local_rows_are_recovered_and_paginated_without_an_incomplete_tail(self):
        path=self.log(11,115)
        with path.open('ab') as output:output.write(b'{"kind":')
        self.log(12,0)
        (path.parent/'arbitrary.jsonl').write_text('{}\n')
        index=self.index()
        self.assertEqual(len(index.page()['rows']),2)
        run='%032x'%11
        self.assertEqual(index.resolve(run),dict(id=run,local=True))
        first=index.local_page(run)
        self.assertEqual((len(first['rows']),first['next_offset']),(100,100))
        last=index.local_page(run,100)
        self.assertEqual((len(last['rows']),last['next_offset']),(15,None))
        self.assertEqual(last['rows'][0]['values']['people'],100)
        self.assertEqual(index.local_page('%032x'%12)['rows'],[])
        for key in ('../outside','0'*32,'X'*32,None):
            with self.assertRaises(ValueError):index.resolve(key)

    def test_summary_survives_history_eviction_shutdown_and_every_terminal_outcome(self):
        index=self.index()
        for i in range(1,62):
            nav=receipt(i,status=('completed','paused','failed','cancelled')[i%4],samples=1)
            self.log(i)
            self.assertTrue(index.record(nav))
        index.close()
        restored=self.index()
        first=restored.page()
        self.assertEqual((len(first['rows']),first['next_offset']),(50,50))
        last=restored.page(offset=50)
        self.assertEqual((len(last['rows']),last['next_offset']),(11,None))
        self.assertEqual(last['rows'][-1]['name'],'route-1')
        self.assertEqual({row['status'] for row in last['rows']},{'paused','cancelled','failed','completed'})
        self.assertTrue(all(restored.local_page(r['run_id'])['rows'] for r in last['rows']))
        for bounds in (dict(offset=-1),dict(limit=101),dict(limit=0),dict(limit=True)):
            with self.assertRaises(ValueError):restored.page(**bounds)

    def test_workspace_recovery_does_not_promote_active_status_or_lose_known_zero_runs(self):
        index=self.index([receipt(1,'completed')])
        index.record(receipt(2,'running'))
        index.record(receipt(3,'cancelled'))
        index.close()
        restored=self.index()
        rows=restored.page()['rows']
        self.assertEqual([r['status'] for r in rows],['cancelled','interrupted','completed'])
        self.assertEqual(rows[0]['reason'],'partial')
        self.assertEqual(restored.local_page(rows[0]['run_id'])['rows'],[])
        with self.assertRaisesRegex(ValueError,'不存在'):restored.local_page('b'*32)

    def test_first_payload_creation_between_index_and_open_is_not_reported_as_a_missing_log(self):
        index=self.index()
        index.record(receipt(7,'running'))
        index.close()
        run='%032x'%7
        path=collection_path(self.data,run)
        original=Path.lstat
        created=[]
        def first_stat(target):
            if target==path and not created:
                created.append(self.log(7))
                raise FileNotFoundError('absent at check, created by first sample')
            return original(target)
        with patch.object(Path,'lstat',first_stat):
            self.assertEqual(len(index.local_page(run)['rows']),1)
        self.assertEqual(created,[path])
        path.unlink()
        index.record(receipt(7,'completed',samples=1))
        with self.assertRaisesRegex(ValueError,'不可用'):index.local_page(run)

    def test_remote_receipt_cannot_be_rebound_to_another_robot_or_a_local_file(self):
        run='%032x'%5
        index=self.index([receipt(5,'cancelled',robot='paired-device')])
        index.close()
        self.log(5)
        restored=self.index()
        self.assertFalse(restored.record(receipt(5,robot='other-device')))
        self.assertFalse(restored.record(receipt(5)))
        self.assertFalse(restored.page(robot_identity='other-device')['rows'][0]['available'])
        self.assertTrue(restored.page(robot_identity='paired-device')['rows'][0]['available'])
        self.assertNotIn('robot',restored.page()['rows'][0])
        self.assertNotIn('paired-device',(self.data/'task-collections'/(run+'.json')).read_text())
        for name in ('other-device',None):
            with self.assertRaisesRegex(ValueError,'机器人'):restored.resolve(run,name)
        with self.assertRaises(ValueError):restored.local_page(run)
        self.assertEqual(restored.resolve(run,'paired-device')['id'],run)

    def test_bad_receipts_symlinks_and_foreign_paths_do_not_register_runs(self):
        local=self.log(1)
        (local.parent/('2'*32+'.json')).write_text('{"run_id":"truncated"')
        (local.parent/('3'*32+'.json')).write_text(json.dumps(dict(run_id='4'*32,local=True,status='completed')))
        linked=local.parent/('5'*32+'.jsonl')
        linked.symlink_to(local)
        index=self.index()
        self.assertEqual([r['run_id'] for r in index.page()['rows']],['%032x'%1])
        with self.assertRaises(ValueError):index.local_page('5'*32)
        moved=self.data/'other-workspace'
        local.parent.rename(moved)
        local.parent.symlink_to(moved,target_is_directory=True)
        self.assertFalse(index.page()['rows'][0]['available'])
        with self.assertRaises(ValueError):index.local_page('%032x'%1)
        with self.assertRaises(ValueError):collection_page(self.data,'%032x'%1,0)
        self.assertEqual(self.index().page()['rows'],[])
        collector=RouteCollection(self.data,'a'*32,'mock',[dict(kind='people_count')],lambda:None)
        with self.assertRaises(ValueError):
            collector._write(dict(kind='people_count'),dict(index=1),dict(values=dict(people=0)))

    def test_late_writer_coalesces_latest_state_and_never_holds_control_lock(self):
        index=self.index()
        entered=threading.Event();release=threading.Event();updated=threading.Event()
        original=index._write
        def stall(row):
            entered.set()
            if not release.wait(3):raise RuntimeError('control path waited for writer')
            original(row)
        def terminal():
            index.record(receipt(9,'paused'))
            index.record(receipt(9,'cancelled'))
            updated.set()
        with patch.object(index,'_write',side_effect=stall):
            index.record(receipt(9,'running'))
            self.assertTrue(entered.wait(1))
            thread=threading.Thread(target=terminal,daemon=True)
            thread.start()
            try:
                self.assertTrue(updated.wait(1))
                self.assertEqual(index.page()['rows'][0]['status'],'cancelled')
            finally:
                release.set();thread.join(1);index.close()
        self.assertEqual(self.index().page()['rows'][0]['status'],'cancelled')

    def test_storage_failure_keeps_memory_receipt_and_retries_on_shutdown(self):
        index=self.index()
        with patch.object(index,'_write',side_effect=OSError('full')):
            self.assertTrue(index.record(receipt(9)))
            index.close()
            self.assertIn('warning',index.page())
        self.assertEqual(index.page()['rows'][0]['status'],'cancelled')
        index.close()
        self.assertEqual(self.index().page()['rows'][0]['status'],'cancelled')


class CollectionIntegrationTests(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path=Path(folder.name)/'workspace.json'

    def app(self):
        app=Platform(Store(self.path))
        self.addCleanup(app.hub.close)
        self.addCleanup(app.collection_index.close)
        self.addCleanup(app.desktop_patrol_counts.finish)
        app.demo=False;app.link=FakeLink()
        app.nav=dict(status='running',execution_state='moving',index=0,route={
            'name':'synthetic','options':{'collectors':[dict(kind='people_count',camera='front',interval_s=2)]}})
        return app

    def test_original_cancelled_run_is_queryable_after_next_route_and_workspace_restart(self):
        app=self.app()
        sampler=Mock()
        sampler.sample.return_value=dict(sampled_at=time.time(),values=dict(people=2))
        with patch('m20.desktop_patrol_counts.SharedPeopleSampler',return_value=sampler):
            app.desktop_patrol_counts.tick()
            run=app.nav['collection_run']['id']
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                if app.resident_navigation.collection_page(run,0)['rows']:break
                time.sleep(.01)
            app.nav.update(status='cancelled',message='operator cancelled')
            app.desktop_patrol_counts.tick()
        app.nav=dict(status='running',route=dict(name='next'))
        self.assertEqual(app.store.value['history'],[])
        self.assertEqual(app.resident_navigation.collection_page(run,0)['rows'][0]['values']['people'],2)
        app.collection_index.close()
        reopened=self.app()
        listing=reopened.hub.get('/api/tasks/collections',dict(offset=['0'],limit=['50']))
        self.assertEqual(len(listing['rows']),1)
        row=listing['rows'][0]
        self.assertEqual((row['run_id'],row['name'],row['status']),(run,'synthetic','cancelled'))
        self.assertTrue(row['local'] and row['available'])
        result=reopened.hub.get('/api/tasks/collection',dict(run_id=[run]))
        self.assertEqual(result['rows'][0]['values']['people'],2)

    def test_remote_api_rechecks_device_and_task_after_the_request_returns(self):
        app=self.app()
        app.collection_index.record(receipt(32,robot='paired'))
        run='%032x'%32
        app.hub.connections.value['targets']['gos']['enabled']=True
        app.hub.connections.value['aos_identity_alias']='other'
        query=dict(run_id=[run])
        with patch.object(app.hub.connections,'endpoint',return_value=('fake','fake')), \
             patch('m20.resident_navigation_client.rpc') as rpc:
            self.assertFalse(app.hub.get('/api/tasks/collections',{})['rows'][0]['available'])
            with self.assertRaisesRegex(ValueError,'机器人'):app.hub.get('/api/tasks/collection',query)
            rpc.assert_not_called()
            app.hub.connections.value['aos_identity_alias']='paired'
            rpc.return_value=dict(ok=True,run_id=run,rows=[])
            self.assertEqual(app.hub.get('/api/tasks/collection',query)['run_id'],run)
            rpc.return_value=dict(ok=True,run_id='a'*32,rows=[])
            with self.assertRaisesRegex(ValueError,'变化'):app.hub.get('/api/tasks/collection',query)
            def late(*args):
                app.hub.detach_context()
                return dict(ok=True,run_id=run,rows=[])
            rpc.side_effect=late
            with self.assertRaisesRegex(ValueError,'变化'):app.hub.get('/api/tasks/collection',query)

    def test_sampler_launch_failure_is_recorded_and_does_not_break_navigation_tick(self):
        app=self.app()
        with patch('m20.desktop_patrol_counts.RouteCollection.start',side_effect=RuntimeError('synthetic')) as start:
            app.desktop_patrol_counts.tick()
            app.desktop_patrol_counts.tick()
            self.assertEqual(start.call_count,1)
        self.assertEqual(app.nav['status'],'running')
        self.assertEqual(app.nav['collection'][0]['state'],'error')
        self.assertEqual(app.collection_index.page()['rows'][0]['status'],'failed')
        self.assertEqual(app.resident_navigation.collection_page(app.nav['collection_run']['id'],0)['rows'],[])
