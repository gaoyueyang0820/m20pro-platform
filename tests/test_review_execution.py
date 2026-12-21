"""Offline release and motion-order regressions. No hardware or sensor I/O."""
import copy
import math
import threading
import time
import unittest
from unittest.mock import Mock, patch

import test_platform as cases
import m20_platform as web
from m20.velocity_order import VelocityOrder
from m20.platform_core import Store
from m20.native_feedback import WaypointProgress
import test_navigation_lifecycle as native_cases


class ControlEpochTests(unittest.TestCase):
    setUp=cases.PlatformTests.setUp
    tearDown=cases.PlatformTests.tearDown

    def payload(self,seq,forward=.2):
        return dict(velocity_client_id='synthetic-browser-1',velocity_seq=seq,
                    server_instance=self.app.instance_id,connection_generation=self.app._plan_generation,
                    forward=forward)

    def test_demo_wheel_action_expires_while_the_joint_session_renews(self):
        a=self.app
        with patch('time.monotonic',return_value=10.) as clock:
            session=a.joint_control('arm',dict(rig_confirmed=True))['session']
            a.joint_control('set',dict(session=session,index=3,value=.5,duration=1.))
            for i in range(1,26):
                clock.return_value=10.+i*.2
                a.joint_control('lease',dict(session=session))
                a.tick(.1)
                self.assertEqual(a.wheels,[.5,0,0,0] if i<5 else [0]*4)
                self.assertAlmostEqual(a.positions[3],min(.5,i*.1))
            self.assertTrue(a.sdk['armed'])
            self.assertIsNone(a.trajectory)

    def test_stop_and_timeout_invalidate_the_previous_leg_anchor(self):
        for operation in ['stop','expire','connect']:
            a=self.app
            token=a.joint_control('arm',dict(rig_confirmed=True))['session']
            a.joint_control('leg',dict(session=token,leg='FL',height=.03))
            self.assertTrue(a.leg_anchor)
            if operation=='stop':a.stop()
            elif operation=='connect':a.connect(dict(mode='demo'))
            else:
                a.lease_monotonic-=1.
                a.tick(.01)
            self.assertIsNone(a.leg_anchor)
            token=a.joint_control('arm',dict(rig_confirmed=True))['session']
            with self.assertRaisesRegex(ValueError,'没有可恢复'):
                a.joint_control('lower',dict(session=token))
            a.joint_control('leg',dict(session=token,leg='HR',height=.03))
            a.stop()

    def test_invalid_parameters_cannot_renew_an_expired_joint_session(self):
        a=self.app
        token=a.joint_control('arm',dict(rig_confirmed=True))['session']
        before=a.lease_monotonic
        with self.assertRaises(ValueError):a.joint_control('set',dict(session=token,index=100))
        self.assertEqual(a.lease_monotonic,before)
        a.lease_monotonic-=1
        with self.assertRaises(ValueError):a.joint_control('lease',dict(session=token))
        self.assertIsNone(a.session)

    def test_velocity_release_cannot_be_overtaken_or_reused_after_reconnect(self):
        a=self.app
        a.set_velocity(self.payload(1))
        old=self.payload(3)
        a.set_velocity(self.payload(4,0))
        with self.assertRaisesRegex(ValueError,'过期'):a.set_velocity(old)
        self.assertFalse(any(a.velocity))
        a.connect(dict(mode='demo'))
        with self.assertRaisesRegex(ValueError,'旧连接'):a.set_velocity(old)
        self.assertFalse(any(a.velocity))
        a.set_velocity(dict(forward=.2))
        self.assertEqual(a.velocity[0],.2)
        a.set_velocity({})

    def test_sdk_release_cannot_be_overtaken_by_an_older_browser_packet(self):
        a=self.app;a.hub.sdk_mode['state']='sdk'
        a.hub.demo_policy.update(vendor_running=True,current_state_id=6)
        a.hub.post('/api/sdk/policy/velocity',self.payload(1))
        a.hub.post('/api/sdk/policy/velocity',self.payload(3,0))
        with self.assertRaisesRegex(ValueError,'过期'):
            a.hub.post('/api/sdk/policy/velocity',self.payload(2))
        self.assertFalse(any(a.velocity))
        a.set_velocity(self.payload(1))
        self.assertTrue(any(a.velocity))

    def test_invalid_order_metadata_does_not_change_sequence(self):
        order=VelocityOrder()
        for key,value in [('velocity_seq',True),('velocity_seq',2**53),('connection_generation',-1),
                          ('connection_generation',1.5),('velocity_client_id','ab'),('server_instance','wrong')]:
            with self.assertRaises(ValueError):order.accept(dict(self.payload(9),**{key:value}))
        order.accept(self.payload(1))
        with self.assertRaises(ValueError):order.accept(self.payload(1))
        order.accept(dict(self.payload(1),velocity_client_id='another-browser-test'))
        order.accept(dict(self.payload(1),connection_generation=1))
        with self.assertRaises(ValueError):order.accept(self.payload(55))

    def test_changed_sdk_context_drops_late_status_and_errors(self):
        for transition in ['change_ip','same_ip','endpoint','session']:
            for failure in [False,True]:
                with self.subTest(transition=transition,failure=failure):
                    a=self.app
                    a.demo=False;a.link=cases.FakeLink();a.config['sdk']='mock'
                    a.sdk.update(armed=False,connected=False,fresh=False);a.session=None
                    entered=threading.Event();release=threading.Event()
                    def reply(*args,**kwargs):
                        entered.set()
                        release.wait(3.)
                        if failure:raise ValueError('synthetic transport failure')
                        return dict(connected=True,armed=True,fresh=True,joints=[dict(position=.123)]*16)
                    with patch.object(a,'proxy',side_effect=reply):
                        worker=threading.Thread(target=a._poll_sdk_once,daemon=True);worker.start()
                        try:
                            self.assertTrue(entered.wait(2.))
                            if transition in ['change_ip','same_ip']:
                                ip='127.0.0.2' if transition=='change_ip' else '127.0.0.1'
                                with patch('m20_platform.RobotLink',return_value=cases.FakeLink()),patch('m20_platform.PPESources',return_value=None):
                                    a.connect(dict(mode='live',ip=ip))
                            elif transition=='endpoint':a.config['sdk']='mock-new'
                            else:a.session='new-local-session'
                            a.sdk.update(connected=failure,fresh=False)
                            expected=copy.deepcopy(a.sdk)
                        finally:release.set();worker.join(3.)
                    self.assertFalse(worker.is_alive())
                    self.assertEqual(a.sdk,expected)
                    self.assertNotEqual(a.positions,[.123]*16)

    def test_stale_status_after_a_real_error_does_not_authorize_a_saved_pose(self):
        a=cases.PlatformTests.live(self);a.config['sdk']='mock'
        a.sdk.update(connected=True,fresh=True)
        a.proxy=Mock(side_effect=ValueError('synthetic transport failure'))
        a._poll_sdk_once()
        self.assertFalse(a.sdk['fresh'])
        with self.assertRaisesRegex(ValueError,'新鲜'):a.joint_control('preview',dict(leg='FL',height=.02))

    def test_training_and_demo_workspace_snapshot_are_scoped(self):
        a=web.Platform(Store(self.app.store.path),demo_workspace=True)
        self.assertEqual(a.training.output,(a.store.path.parent/'training').resolve())
        self.assertTrue(a.snapshot()['demo_workspace'])
        self.assertEqual(a.snapshot()['basic_age_s'],0.)
        self.assertEqual(a.snapshot()['sdk_mode'],'normal')
        a.hub.close();a.training.close();a.collection_index.close()
        b=cases.PlatformTests.live(self)
        b.link.records[1002,6]['at']-=3
        self.assertIsNone(b.snapshot()['basic_age_s'])


class NativeFeedbackTests(unittest.TestCase):
    setUp=cases.PlatformTests.setUp
    tearDown=cases.PlatformTests.tearDown
    ready=native_cases.NavigationLifecycleTests.ready
    route=native_cases.NavigationLifecycleTests.route

    def arrive(self):
        a=self.app
        a.link.put(1007,1,dict(Value=a.nav['value'],Status=4,ErrorCode=0));a.tick(.01)

    def test_receipt_and_moving_feedback_do_not_record_completion(self):
        a=self.app;r=self.route();a.navigation_request('start',dict(id=r['id']))
        self.arrive()
        a.link.put(1004,1,dict(ErrorCode=0),seq=a.cancel_request['seq'])
        a.link.put(1007,1,dict(Value=a.nav['value'],Status=0))
        a.link.put(1002,4,dict(MotionStatus=dict(LinearX=.25,LinearY=0.,OmegaZ=0.)))
        a.tick(.01)
        self.assertEqual(a.nav['status'],'cancelling')
        self.assertTrue(a.nav['cancel_acknowledged'])
        self.assertFalse(a.nav['stop_confirmed']);self.assertEqual(a.store.value['history'],[])
        a.cancel_request['sent_at']-=10
        a.link.records[1004,1]['at']-=5
        cases.parked(a);a.tick(.01);a.tick(.01)
        self.assertTrue(a.nav['stop_confirmed'])
        self.assertEqual(a.nav['status'],'completed')
        self.assertEqual(len(a.store.value['history']),1)

    def test_active_or_invalid_stop_feedback_never_confirms_idle(self):
        a=self.app;r=self.route();a.start_route(dict(id=r['id']))
        a.stop()
        a.link.put(1004,1,dict(ErrorCode=0),seq=a.cancel_request['seq'])
        for status,velocity in [(3,0.),(0,False),(0,float('nan')),(0,None),(False,0.)]:
            a.link.put(1007,1,dict(Status=status,Value=a.nav['value']))
            a.link.put(1002,4,dict(MotionStatus=dict(LinearX=velocity,LinearY=0,OmegaZ=0)))
            a.tick(.01)
            self.assertEqual(a.nav['status'],'cancelling')
        cases.parked(a);a.tick(.01)
        self.assertEqual(a.nav['status'],'cancelled')

    def test_stale_or_superseded_terminal_never_beats_active_target(self):
        a=self.app;r=self.route();a.start_route(dict(id=r['id']))
        for age in (.2,12.):
            t=time.monotonic()
            a.nav.update(sent_monotonic=t-20,sent_at=time.time()-20)
            a.link.put(1003,1,dict(Status=4,Value=a.nav['value'],ErrorCode=0))
            a.link.records[1003,1]['monotonic_at']=t-age
            a.link.put(1007,1,dict(Status=3,Value=a.nav['value'],ErrorCode=0))
            a.link.records[1007,1]['monotonic_at']=t-.01
            a.tick(.01)
            self.assertEqual(a.nav['completed'],0)
            self.assertEqual(a.nav['status'],'running')
        a.link.put(1007,1,dict(Status=0,Value=a.nav['value'],ErrorCode=0))
        a.tick(.01);self.assertEqual(a.nav['completed'],0)
        self.arrive()
        self.assertEqual(a.nav['completed'],1)

    def test_oscillation_cannot_refresh_progress_but_new_detour_cells_can(self):
        a=self.app;r=self.route()
        clock=100.
        with patch('time.monotonic',return_value=clock) as mono,patch('time.time',return_value=1000.) as wall:
            self.ready();a.link.put(1007,1,dict(Status=0,Value=0))
            a.start_route(dict(id=r['id']))
            for i in range(32):
                wall.return_value=1000.+i;mono.return_value=clock+i
                self.ready(x=.16*(i%2));a.link.put(1007,1,dict(Value=a.nav['value'],Status=3,ErrorCode=0))
                a.tick(.01)
            self.assertEqual(a.nav['stop_reason'],'no_progress')
            self.assertEqual(a.nav['status'],'cancelling')
            self.assertEqual(sum(p.get('type')==1004 for p in a.link.sent),1)
        progress=WaypointProgress()
        for i in range(30):
            elapsed,_=progress.observe((1.,i*.21),4+i*.21,1.,i*2.)
            self.assertLess(elapsed,3)
        for i in range(30):
            elapsed,_=progress.observe((1.,(29-i%2)*.21),4+(29-i%2)*.21,1.,60.+i)
        self.assertGreaterEqual(elapsed,25.)

    def test_single_goal_resume_uses_present_pose_and_same_destination(self):
        a=self.app;self.route();a.pose.update(PosX=0.,PosY=0.,Yaw=0.)
        p=a.navigation_request('plan',dict(map_id='test',x=4.,y=0.,yaw=.8))
        a.navigation_request('goal',dict(map_id='test',plan_id=p['plan_id']))
        a._cancel_navigation('pause','paused');self.ready(x=1.);cases.parked(a);a.tick(.01)
        self.assertEqual(a.nav['status'],'paused')
        a.resume_route()
        goals=[p['items'] for p in a.link.sent if p.get('type')==1003]
        self.assertEqual(len(goals),2)
        self.assertEqual([g['PosX'] for g in goals],[4.,4.])
        self.assertEqual(goals[-1]['AngleYaw'],.8)
        self.assertNotEqual(goals[0]['Value'],goals[1]['Value'])
        self.assertEqual(a.nav['route']['preview_start'][0],1.)

    def test_saved_and_resumed_wrong_grid_never_dispatch(self):
        a=self.app;r=self.route()
        a.store.value['maps'][0]['grid_id']=7
        with self.assertRaisesRegex(ValueError,'栅格'):a.navigation_request('start',dict(id=r['id']))
        self.assertFalse(a.link.sent)
        a.store.value['maps'][0]['grid_id']=0
        a.start_route(dict(id=r['id']));a._cancel_navigation('pause','paused')
        cases.parked(a);a.tick(.01)
        previous=list(a.link.sent)
        (a.store.path.parent/'maps'/'test.pgm').write_bytes(cases.synthetic_grid()[:-1]+b'\x00')
        with self.assertRaisesRegex(ValueError,'地图'):a.resume_route()
        self.assertEqual(a.nav['status'],'paused')
        self.assertEqual(a.link.sent,previous)

    def test_partial_save_preserves_old_options_auto_heading_and_explicit_zero(self):
        a=self.app;self.route()
        opts=dict(nav_mode=0,speed=2,gait='stair',manner=1,pause_at_point=False)
        points=[dict(x=0,y=2,yaw=None,type=0),dict(x=2,y=2,yaw=0)]
        r=a.route_save(dict(name='original',map_id='test',points=points,options=opts))['route']
        updated=a.route_save(dict(name='renamed',id=r['id'],map_id='test',points=points))['route']
        self.assertEqual(updated['options'],r['options'])
        partial=a.route_save(dict(name='again',id=r['id'],map_id='test',points=points,options=dict(speed=1)))['route']
        self.assertEqual(partial['options']['gait'],'stair')
        self.assertEqual(partial['options']['speed'],1)
        for x,y in [(10.,0.),(0.,10.)]:
            with self.assertRaisesRegex(ValueError,'地图范围'):
                a.route_save(dict(name='edge',map_id='test',points=[dict(x=x,y=y)]))
        a.start_route(dict(id=r['id'],nav_mode=1,gait='flat',speed=1,manner=0))
        self.assertAlmostEqual(a.link.sent[-1]['items']['AngleYaw'],math.pi/2)
        self.assertEqual(a.link.sent[-1]['items']['PointInfo'],0)
        self.assertIsNone(partial['points'][0]['yaw'])
        self.arrive()
        self.assertEqual(a.link.sent[-1]['items']['AngleYaw'],0.)

    def test_station_failure_stays_on_same_point_and_success_commits_once(self):
        for total in (1,2):
            with self.subTest(total=total):
                a=self.app;self.route()
                points=[dict(x=4.,y=0.,station_action=dict(camera='front')),dict(x=5.,y=0.)][:total]
                r=a.route_save(dict(name='counts',map_id='test',points=points))['route']
                a.start_route(dict(id=r['id']))
                self.arrive();cases.parked(a);self.ready(x=4.);cases.station_stamps(a)
                def inline(*,target,**kw):
                    return Mock(start=target)
                with patch('threading.Thread',side_effect=inline),patch.object(web,'count_at_station',side_effect=[ValueError('synthetic gap'),dict(people=3,samples=[2,3,3])]) as count:
                    a.tick(.01)
                    self.assertEqual((a.nav['status'],a.nav['index'],a.nav['completed']),('paused',0,0))
                    self.assertEqual(a.nav['station_pending']['index'],0)
                    a.resume_route()
                    self.assertEqual(count.call_count,2)
                    self.assertNotIn('station_pending',a.nav)
                    self.assertEqual(a.nav['completed'],1)
                    self.assertEqual(len(a.nav['station_results']),2)
                    self.assertEqual(a.nav['station_results'][1]['people'],3)
                    self.assertEqual(a.nav['status'],'completed' if total==1 else 'running')
                    self.assertEqual([p['items']['PosX'] for p in a.link.sent if p.get('type')==1003],[4.,5.][:total])

    def test_pre_stop_pose_cannot_trigger_a_station_job(self):
        a=self.app;self.route()
        r=a.route_save(dict(name='station',map_id='test',points=[dict(x=4.,y=0.,station_action=dict(camera='front'))]))['route']
        a.start_route(dict(id=r['id']));self.ready(x=4.);self.arrive();cases.parked(a)
        with patch.object(web,'count_at_station') as run:
            a.tick(.01);run.assert_not_called()
            self.assertEqual(a.nav['status'],'cancelling')
            a.nav['station_pending']['settled']['observed']-=3.
            a.tick(.01);run.assert_not_called()
        self.assertEqual(a.nav['status'],'paused')
        self.assertEqual(a.nav['index'],0)

    def test_station_requires_measured_goal_before_counting(self):
        a=self.app;self.route()
        r=a.route_save(dict(name='station',map_id='test',points=[dict(x=4.,y=0.,station_action=dict(camera='front'))]))['route']
        a.start_route(dict(id=r['id']));self.arrive()
        cases.parked(a);self.ready(x=3.);cases.station_stamps(a)
        with patch.object(web,'count_at_station') as run:a.tick(.01);run.assert_not_called()
        self.assertEqual(a.nav['status'],'paused')
        self.assertEqual(a.nav['completed'],0)
        self.assertEqual(a.nav['waypoint_reports'][0]['status'],'out_of_tolerance')

    def test_desktop_stop_and_onboard_stop_are_distinct_capabilities(self):
        a=self.app;r=self.route()
        a.resident_navigation.capabilities=Mock(return_value=dict(available=True,policies=['stop','finish']))
        req=dict(id=r['id'],explicit_execution=True,engine='native',disconnect_policy='resident_stop',nav_mode=1)
        with self.assertRaisesRegex(ValueError,'不支持'):a.navigation_request('start',req)
        self.assertFalse(a.link.sent)
        with patch.object(a.resident_navigation,'prepared') as submit:
            a.resident_navigation.capabilities.return_value['policies'].append('resident_stop')
            a.navigation_request('start',req)
            submit.assert_called_once()
            self.assertEqual(a.nav['stop_executor'],'nos')
            self.assertEqual(a.nav['disconnect_policy'],'resident_stop')
        self.assertFalse(any(x.get('type')==1003 for x in a.link.sent))
