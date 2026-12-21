"""Local synthetic grids and in-memory links only, no ROS or device calls."""
import base64
import copy
import math
import shutil
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from bridge import root_actions
from bridge.gos_navigation import pack_grid, unpack_grid
from m20.localization_runtime import OperationCancelled
from m20.map_fusion import read_grid
from m20.map_grid import grid_cell, grid_parameters, parse_grid_yaml, pgm_pixels
from m20.navigation_planner import GridPlanner
from m20.platform_core import Store
from m20_platform import Platform
from test_platform import FakeLink


class MapGridSafetyTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.app = Platform(Store(Path(tmp.name)/'workspace.json'))
        self.hub = self.app.hub
        self.addCleanup(self.hub.close)
        self.maps = self.hub.demo_maps
        self.folder = self.maps.maps/'demo-yard'
        self.yaml = self.folder/'occ_grid.yaml'
        self.pgm = self.folder/'occ_grid.pgm'

    def test_scientific_notation_matches_every_pixel_in_service_fusion_planner_and_gos(self):
        self.yaml.write_text('''image: occ_grid.pgm
    resolution : 1.0E-1  # metres
    origin: [ -1.6e1 , -11 , +0.0 ]  # lower left
    negate: 0
    occupied_thresh: 6.5e-1
    free_thresh: 1.96e-1 # free
''')
        grid = self.maps.grid()
        raw, opts = unpack_grid(pack_grid(self.pgm.read_bytes(), grid))
        self.assertEqual(opts, dict(resolution=.1, origin=[-16, -11, 0], negate=0,
                                    free_thresh=.196, occupied_thresh=.65))
        mask = read_grid(self.folder)['image'] == 254
        np.testing.assert_array_equal(mask, GridPlanner(raw, **opts).free)
        self.assertEqual(int(mask.sum()), 68644)

    def test_exact_probability_threshold_stays_unknown_with_either_negation(self):
        for negate, level in ((0,204),(1,51)):
            self.pgm.write_bytes(b'P5\n2 2\n255\n'+bytes([level])*4)
            self.yaml.write_text('resolution: .1\norigin: [0,0,0]\nnegate: %d\nfree_thresh: .2\n'%negate)
            raw, options=unpack_grid(pack_grid(self.pgm.read_bytes(),self.maps.grid()))
            self.assertFalse(GridPlanner(raw,**options).free.any())
            self.assertTrue((read_grid(self.folder)['image']==205).all())

    def test_invalid_scalar_and_truncated_config_never_replace_good_cache(self):
        cached = self.hub.sync_map(dict(name='demo-yard'))['map']
        previous = copy.deepcopy(cached)
        original = self.yaml.read_text()
        for field, bad in [('free_thresh: 0.196', 'free_thresh: 1.96e-'),
                           ('free_thresh: 0.196', 'free_thresh: nan'),
                           ('free_thresh: 0.196', 'free_thresh: '),
                           ('free_thresh: 0.196', 'free_thresh: .7'),
                           ('free_thresh: 0.196', 'free_thresh: 0.1\nfree_thresh: .2'),
                           ('occupied_thresh: 0.65', 'occupied_thresh: 0.65suffix'),
                           ('negate: 0', 'negate: 01x'),
                           ('resolution: 0.1', ''), ('resolution: 0.1', 'resolution: 0'),
                           ('origin: [-16, -11, 0]', ''), ('origin: [-16, -11, 0]', 'origin: [1,2,.3]')]:
            with self.subTest(bad=bad):
                self.yaml.write_text(original.replace(field, bad))
                with self.assertRaises(ValueError):
                    self.hub.sync_map(dict(name='demo-yard'))
                with self.assertRaises(ValueError):
                    read_grid(self.folder)
                self.assertEqual(self.app.store.value['maps'], [previous])
        self.assertEqual(parse_grid_yaml('origin: [0,0,0]\nresolution: .1')['free_thresh'], .196)

    def test_shared_validation_and_pgm_limits(self):
        raw = self.pgm.read_bytes()
        good = pack_grid(raw, self.maps.grid())
        for change in (dict(free_thresh=True), dict(free_thresh=math.inf), dict(negate=-1),
                       dict(free_thresh=.7), dict(resolution='1e-'), dict(origin=[0, 0, .05])):
            with self.subTest(change=change):
                with self.assertRaises(ValueError):
                    unpack_grid(dict(good, **change))
                with self.assertRaises(ValueError):
                    GridPlanner(raw, **dict(dict(resolution=.1, origin=[0,0,0]), **change))
                with self.assertRaises(ValueError):
                    grid_parameters(change)
        self.assertEqual(len(pgm_pixels(b'P5\n2000 2000\n255\n'+b'\xfe'*4_000_000)[2]), 4_000_000)
        for bad in (b'P2\n1 1\n255\n-1', b'P2\n1 1\n255\n2x', b'P5\n1 1\n1\n\x02',
                    b'P5\n-1 -1\n255\n\xff', b'P5\n2001 2000\n255\n', b'P5\n1 1\n255\n'):
            with self.assertRaises(ValueError):
                pgm_pixels(bad)

    def test_grid_cell_half_open_even_at_adjacent_representable_float(self):
        row = dict(width=320, height=220, origin=[-16,-11,0], resolution=.1)
        self.assertEqual(grid_cell(row, -16, -11), (0,0))
        last=(math.nextafter(16.,0), math.nextafter(11.,0))
        self.assertEqual(grid_cell(row,*last), (319,219))
        planner=GridPlanner(self.pgm.read_bytes(), .1, row['origin'])
        self.assertEqual(planner.cell(*last),(319,0))
        self.assertEqual(planner.cell(16.,11.),(320,-1))
        for x, y in ((16.,0),(0,11.),(math.nextafter(-16.,-17.),0),(0,math.nextafter(-11.,-12.))):
            with self.assertRaises(ValueError):
                grid_cell(row, x, y)

    def wait_job(self, req):
        reply = self.hub.post('/api/maps/library/apply', req)
        deadline = time.monotonic()+3
        while time.monotonic()<deadline:
            result = self.hub.operations.get(reply['job_id'])
            if result['status'] != 'running':
                return result
            time.sleep(.01)
        self.fail('map activation did not finish')

    def test_preflight_missing_grid_oversize_and_bad_config_leave_active_pointer_untouched(self):
        folder = self.maps.maps/'candidate'
        shutil.copytree(self.folder, folder)
        cached = self.hub.sync_map(dict(name='demo-yard'))['map']
        for variant in ('missing','oversize','bad_yaml','truncated'):
            with self.subTest(variant=variant):
                if variant=='oversize':
                    (folder/'occ_grid.pgm').write_bytes(b'P5\n2001 2000\n255\n'+b'\xfe'*4_002_000)
                if variant=='bad_yaml':
                    shutil.copyfile(self.pgm, folder/'occ_grid.pgm')
                    (folder/'occ_grid.yaml').write_text('resolution: .1\norigin: [1, 2]')
                if variant=='truncated':
                    shutil.copyfile(self.yaml, folder/'occ_grid.yaml')
                    (folder/'occ_grid.pgm').write_bytes(b'P5\n2 2\n255\n\xff')
                with patch.object(self.maps, 'dispatch', wraps=self.maps.dispatch) as calls:
                    result = self.wait_job(dict(name='candidate', grid_id=4 if variant=='missing' else 0))
                self.assertEqual(result['status'], 'failed', result)
                self.assertNotIn('/maps/apply', [c.args[0] for c in calls.call_args_list])
                self.assertEqual(self.maps.library()['active'], 'demo-yard')
                self.assertTrue(cached['verified_for_robot'])

    def test_legacy_apply_preserves_the_requested_grid_id(self):
        with patch.object(self.hub,'post',wraps=self.hub.post) as post,patch.object(self.hub,'mutate') as mutate:
            self.hub.post('/api/nos/action',dict(action='apply',name='demo-yard',grid_id=7))
            self.assertEqual(post.call_args.args[1]['grid_id'],7)
            mutate.assert_called_once()
            with self.assertRaisesRegex(ValueError,'7 号栅格'):
                mutate.call_args.args[1](lambda *_:None)

    def test_grid_changed_between_read_and_commit_is_rejected_by_both_executors(self):
        folder = self.maps.maps/'candidate'
        shutil.copytree(self.folder, folder)
        expected = self.maps.grid('candidate')['fingerprint']
        (folder/'occ_grid.pgm').write_bytes(self.pgm.read_bytes()[:-1]+b'\x00')
        req = dict(name='candidate',grid_id=0,expected_grid_fingerprint=expected)
        with self.assertRaisesRegex(ValueError,'版本'):
            self.maps.dispatch('/maps/apply', req)
        with patch.object(root_actions, 'run') as run:
            with self.assertRaisesRegex(ValueError,'版本'):
                root_actions.execute(dict(req,action='apply'),self.maps.maps,self.maps.data)
            run.assert_not_called()
        self.assertEqual(self.maps.library()['active'],'demo-yard')

    def test_same_name_revisions_keep_old_waypoint_and_its_pixels(self):
        original = self.hub.sync_map(dict(name='demo-yard'))['map']
        route = self.app.route_save(dict(name='inspection',map_id=original['id'],points=[dict(x=0,y=0)]))['route']
        self.assertEqual(route['fingerprint'],original['fingerprint'])
        pixels = self.pgm.read_bytes()
        self.pgm.write_bytes(pixels[:-1]+b'\x00')
        changed = self.hub.sync_map(dict(name='demo-yard'))['map']
        self.assertNotEqual(changed['id'], original['id'])
        self.assertNotEqual(changed['fingerprint'], original['fingerprint'])
        self.assertEqual(route['map_id'], original['id'])
        self.assertEqual((self.hub.data/'maps'/(original['id']+'.pgm')).read_bytes(), pixels)
        with self.assertRaises(ValueError):
            self.hub.verify_navigation_map(original, original['fingerprint'])
        self.assertFalse(original['verified_for_robot'])
        self.assertTrue(changed['verified_for_robot'])
        self.yaml.write_text(self.yaml.read_text().replace('0.196','0.18'))
        next_grid = self.hub.sync_map(dict(name='demo-yard'))['map']
        self.assertNotEqual(next_grid['id'], changed['id'])
        (self.folder/'occ_grid_id_map.toml').write_text('[[grids]]\nid=0\n')
        self.assertNotEqual(self.hub.sync_map(dict(name='demo-yard'))['map']['id'], next_grid['id'])

    def test_verify_uses_active_list_and_grid_even_for_verified_cache_and_same_ip(self):
        selected = self.hub.sync_map(dict(name='demo-yard'))['map']
        self.app.demo=False
        self.app.link=FakeLink()
        selected.update(demo=False,robot_ip=self.app.link.ip)
        responses={'/maps/list':self.maps.library(),'/maps/grid':self.maps.grid()}
        with patch.object(self.hub,'remote_maps',side_effect=lambda path,*a,**kw:responses[path]) as rpc:
            responses['/maps/list']['maps'][0]['grids']=[1]
            with self.assertRaisesRegex(ValueError,'栅格'):
                self.hub.verify_navigation_map(selected)
            self.assertEqual(rpc.call_count,1)
            responses['/maps/list']=self.maps.library()
            responses['/maps/grid']['name']='改名后'
            self.assertEqual(self.hub.verify_navigation_map(selected)['fingerprint'],selected['fingerprint'])
            for field, value in [('active',False),('grid_id',1),('origin',[0,0,0]),
                                 ('pgm',base64.b64encode(self.pgm.read_bytes()[:-1]+b'\x01').decode())]:
                responses['/maps/grid']=dict(self.maps.grid(),**{field:value})
                with self.assertRaises(ValueError):
                    self.hub.verify_navigation_map(selected)

    def test_refinement_does_not_hold_either_state_lock_or_retarget_a_late_call(self):
        for action in ('poll','enable','disable','generate'):
            for sent in (False,True):
                with self.subTest(action=action,already_sent=sent):
                    app=self.app;app.demo=False;app.link=FakeLink()
                    learning=app.map_learning;learning.reset()
                    entered=threading.Event();release=threading.Event();switched=threading.Event()
                    errors=[]
                    original=self.hub.proxy
                    def block():
                        entered.set()
                        if not release.wait(3):raise AssertionError('operation blocked connection change')
                    def proxy(*args,**kwargs):
                        if not sent:block()
                        return original(*args,**kwargs)
                    def rpc(*args,**kwargs):
                        if sent:block()
                        return dict(enabled=True,frames=700,state='collecting')
                    def caller():
                        try:
                            if action=='poll':learning.poll()
                            else:learning.control(dict(action=action))
                        except OperationCancelled:pass
                        except Exception as error:errors.append(error)
                    def switch():
                        with app.lock:
                            app.stop()
                            learning.reset()
                            self.hub.detach_context()
                            app.link=FakeLink()  # Same address is a different connection.
                            switched.set()
                    with patch.object(self.hub,'proxy',side_effect=proxy),patch('m20.platform_hub.rpc',side_effect=rpc) as calls:
                        worker=threading.Thread(target=caller,daemon=True)
                        worker.start();self.assertTrue(entered.wait(1))
                        switcher=threading.Thread(target=switch,daemon=True)
                        switcher.start()
                        try:self.assertTrue(switched.wait(1),'switch and stop must finish before RPC unblocks')
                        finally:release.set()
                        switcher.join(1);worker.join(1)
                        self.assertFalse(worker.is_alive() or switcher.is_alive())
                        self.assertEqual(calls.call_count,int(sent))
                    self.assertFalse(errors,errors)
                    self.assertEqual(learning.snapshot()['frames'],0)
                    self.assertFalse(learning.enabled)
                    self.assertFalse(learning.pending_disable)


    def test_queued_control_cannot_run_on_replacement_connection(self):
        app=self.app
        app.demo=False;app.link=FakeLink()
        learning=app.map_learning
        errors=[]
        def queued():
            try:learning.control(dict(action='generate'))
            except OperationCancelled:errors.append('cancelled')
        with patch.object(self.hub,'proxy') as proxy,learning._operation() as ticket:
            waiting=threading.Event()
            original=ticket[1][0].wait
            def wait(*args,**kwargs):
                waiting.set()
                return original(*args,**kwargs)
            with patch.object(ticket[1][0],'wait',side_effect=wait):
                worker=threading.Thread(target=queued,daemon=True)
                worker.start()
                self.assertTrue(waiting.wait(1))
                with app.lock:
                    learning.reset()
                    self.hub.detach_context()
                    app.link=FakeLink()
                worker.join(1)
            self.assertFalse(worker.is_alive())
            proxy.assert_not_called()
        self.assertEqual(errors,['cancelled'])
