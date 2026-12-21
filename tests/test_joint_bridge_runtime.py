"""Synthetic DDS values and a fake clock. No ROS or hardware access."""
import json
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'bridge'))
import sdk_agent
from sdk_bridge import JointController
from m20.platform_core import JOINTS, NEUTRAL


class JointBridgeRuntimeTests(unittest.TestCase):
    def setUp(self):
        clock=patch('sdk_bridge.time.monotonic',return_value=100.)
        self.clock=clock.start()
        self.addCleanup(clock.stop)
        self.cal=dict(frame='urdf_radians',verified=True,sdk_mode_verified=True,
                      joints=[dict(name=j['name'],direction=1 if i//4%2==0 else -1,
                                   offset_rad=.02,minimum=-3.,maximum=3.) for i,j in enumerate(JOINTS)])
        self.control=JointController(self.cal)
        self.raw=[SimpleNamespace(position=(NEUTRAL[i]-c['offset_rad'])*c['direction'],
                                  velocity=0,torque=0,motion_temp=30,driver_temp=30,status_word=1)
                  for i,c in enumerate(self.cal['joints'])]
        self.imu=SimpleNamespace(**dict.fromkeys('roll pitch yaw acc_x acc_y acc_z omega_x omega_y omega_z'.split(),0.))
        self.session='first-synthetic-session'
        self.refresh(0)
        self.arm()

    def refresh(self,tick):
        self.clock.return_value=100.+tick/10
        self.control.feedback(self.raw,(9,tick))
        self.control.imu_feedback(self.imu,(9,tick))

    def arm(self):
        self.control.dispatch('/arm',dict(session=self.session,rig_confirmed=True))

    def move(self,velocity=.5):
        self.control.dispatch('/trajectory',dict(session=self.session,positions=[.1]+NEUTRAL[1:],
                                               wheels=[velocity]*4,duration=1.))

    def test_deadline_zeros_all_wheels_while_holding_leg_until_lease_expires(self):
        self.move()
        for tick in range(1,51):
            self.refresh(tick)
            if tick%2==0:self.control.dispatch('/lease',dict(session=self.session))
            rows=self.control.command()
            self.assertEqual([abs(r['velocity']) for r in rows[3::4]],[.5 if tick<10 else 0.]*4)
            self.assertTrue(self.control.armed)
            if tick>=10:
                self.assertIsNone(self.control.trajectory)
                self.assertAlmostEqual(rows[0]['position'],(.1-self.cal['joints'][0]['offset_rad'])*self.cal['joints'][0]['direction'])
                self.assertEqual(rows[0]['kp'],20.)
        self.refresh(55)
        with self.assertRaises(ValueError):self.control.dispatch('/lease',dict(session=self.session))
        self.assertTrue(all(r['kp']==r['velocity']==0 for r in self.control.command()))

    def test_replace_cancel_and_old_token_cannot_revive_action(self):
        self.move()
        for tick in range(1,16):
            self.refresh(tick)
            if tick%2==0:self.control.dispatch('/lease',dict(session=self.session))
            if tick==5:self.move(.25)
            self.assertEqual(abs(self.control.command()[3]['velocity']),.5 if tick<5 else .25 if tick<15 else 0.)
        self.move()
        self.control.stop()
        old=self.session
        self.session='second-synthetic-session'
        self.arm()
        with self.assertRaises(ValueError):self.control.dispatch('/lease',dict(session=old))
        self.assertTrue(self.control.armed)
        self.assertTrue(all(r['velocity']==0 for r in self.control.command()))

    def test_duplicate_older_and_unstamped_packets_never_refresh_or_replace(self):
        self.move()
        self.raw[0].position+=.4
        self.clock.return_value+=.12
        for stamp in [(9,0),None]:
            self.control.feedback(self.raw,stamp)
            self.control.imu_feedback(self.imu,stamp)
            self.assertEqual((self.control.rx,self.control.imu_rx),(100.,100.))
            self.assertAlmostEqual(self.control.joints[0]['position'],0.)
        self.clock.return_value+=.05
        self.assertFalse(self.control.healthy())
        for stamp in [(8,0),(9,0),(8,1),(9,0)]:
            self.control.feedback(self.raw,stamp)
            self.control.imu_feedback(self.imu,stamp)
            self.assertFalse(self.control.healthy())
            self.assertAlmostEqual(self.control.joints[0]['position'],0.)
        self.assertFalse(self.control.status()['armed'])
        self.assertIsNone(self.control.session)
        self.assertTrue(all(not j['fresh'] for j in self.control.status()['joints']))
        self.assertTrue(all(r['kp']==r['velocity']==0 for r in self.control.command()))

    def test_rollback_invalidates_both_streams_and_requires_explicit_rearm(self):
        self.move()
        self.control.imu_feedback(self.imu,(8,999999999))
        self.assertIsNone(self.control.session)
        self.control.imu_feedback(self.imu,(10,0))
        with self.assertRaises(ValueError):self.arm()
        self.control.feedback(self.raw,(10,0))
        self.assertTrue(self.control.healthy())
        self.assertFalse(self.control.armed)
        self.session='second-synthetic-session'
        self.arm()
        self.assertEqual(self.control.command()[3]['velocity'],0.)

    def test_cancel_during_worker_start_discards_late_health_response(self):
        with tempfile.TemporaryDirectory() as temp:
            agent=sdk_agent.SDKAgent(data=temp)
            agent.calibration.write_text(json.dumps(self.cal))
            worker=Mock()
            worker.poll.return_value=None
            def rpc(path,req=None):
                if path=='/status':
                    agent.stop()
                    return dict(healthy=True)
                self.assertEqual(path,'/stop')
            with patch.object(sdk_agent.subprocess,'Popen',return_value=worker),patch.object(agent,'worker_rpc',side_effect=rpc):
                with self.assertRaisesRegex(ValueError,'取消'):
                    agent.dispatch('/arm',dict(mode_confirmed=True,rig_confirmed=True,session=self.session))

    def test_sdk_release_fences_late_browser_commands_and_reused_sequences(self):
        policy=sdk_agent.RosPolicy.__new__(sdk_agent.RosPolicy)
        policy.lock=threading.RLock()
        policy.rx=100.
        policy.state=dict(current_state_id=6,source='ros2',telemetry_fresh=True,safety_mode=0)
        command=dict(velocity_client_id='test-browser-id-1',velocity_seq=1,
                     server_instance='a'*32,connection_generation=3,forward=.3)
        policy.set_velocity(command)
        policy.set_velocity(dict(command,velocity_seq=3,forward=0.))
        for packet in (dict(command,velocity_seq=2),dict(command,velocity_seq=3),
                       dict(command,connection_generation=2,velocity_seq=4),dict(command,velocity_seq=True)):
            with self.assertRaises(ValueError):policy.set_velocity(packet)
            self.assertFalse(any(policy.velocity))
        policy.set_velocity(dict(command,connection_generation=4))
        self.assertEqual(policy.velocity,[.3,0.,0.])
        policy.set_velocity(dict(forward=0.))
        self.assertFalse(any(policy.velocity))

    def test_policy_rejects_older_status_and_telemetry_but_keeps_idle_ack(self):
        policy=sdk_agent.RosPolicy.__new__(sdk_agent.RosPolicy)
        policy.lock=threading.RLock();policy.state={};policy.rx=None
        policy.last_header=None;policy.last_joint=0.;policy.last_imu=0.
        policy.velocity=[0.,0.,0.];policy.pending_zero=False;policy.until=0.
        policy.Twist=lambda:SimpleNamespace(linear=SimpleNamespace(x=0.,y=0.),angular=SimpleNamespace(z=0.))
        policy.velocities=Mock()
        def message(seq,joint,imu,state=6):
            joints=SimpleNamespace(name=[j['name'] for j in JOINTS],position=[joint]*16,velocity=[0]*16,effort=[])
            return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=9,nanosec=seq)),
                                   joints=joints,telemetry_fresh=True,joint_stamp=joint,imu_stamp=imu,
                                   command_source='ros2',safety_mode=0,current_state_id=state,current_state=str(state),
                                   requested_state='idle',command_timed_out=False,rejected_commands=0)
        policy.feedback(message(2,10.,10.))
        policy.set_velocity(dict(forward=.2))
        self.clock.return_value+=.1
        policy.feedback(message(2,9.,9.))
        self.assertEqual(policy.rx,100.)
        self.assertEqual(policy.status()['joints'][0]['position'],10.)
        policy.feedback(message(1,9.,9.))
        self.assertFalse(policy.status()['fresh'])
        policy.tick()
        self.assertEqual(policy.velocities.publish.call_args.args[0].linear.x,0.)
        policy.feedback(message(3,9.,11.,state=0))
        status=policy.status()
        self.assertTrue(status['fresh']);self.assertFalse(status['telemetry_fresh'])
        self.assertEqual(status['current_state_id'],0)
        self.assertEqual(status['joints'][0]['position'],10.)
        policy.feedback(message(4,11.,11.))
        with self.assertRaises(ValueError):policy.set_velocity(dict(forward=.2))
        policy.feedback(message(5,12.,12.))
        policy.set_velocity(dict(forward=.2))
        self.clock.return_value+=.26
        policy.tick()
        self.assertFalse(policy.status()['telemetry_fresh'])
        self.assertFalse(any(policy.velocity))

    def test_late_new_feedback_cannot_rearm_after_watchdog_gap(self):
        self.move()
        self.refresh(2)
        self.assertTrue(self.control.healthy())
        self.assertFalse(self.control.armed)
        self.assertIsNone(self.control.session)
        self.assertFalse(any(r['velocity'] for r in self.control.command()))
