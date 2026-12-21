"""Synthetic routes, measured feedback and GOS executor with the in-process fake link."""
import json
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import test_gos_patrol as fixtures
from m20.point_navigation import PointNavigator, station_pose
from m20.waypoint_evidence import WaypointMismatch, record_waypoint, waypoint_report
from test_navigation_planning_v3 import image_room, planner


def station(**changes):
    return dict(dict(x=2.,y=3.,yaw=0.,type=1,station_action=dict(camera='front')),**changes)


class WaypointEvidenceTests(unittest.TestCase):
    def join(self,points,pause=False):
        p=planner(image_room(100,80))
        start=p.plan([3.,3.,0.],[points[0]['x'],points[0]['y']],points[0]['yaw'],goal_tolerance=.65)
        navigator=PointNavigator(SimpleNamespace(station_action=Mock()))
        navigator.nav=dict(route=dict(points=points,options=dict(pause_at_point=pause)))
        joined,goals,covered=navigator._join_waypoints(p,start,0)
        self.assertEqual(p.goal_tolerance,0.,'speculative goal tolerance must not leak into a replan')
        return navigator,joined,goals,covered

    def test_wall_side_station_is_never_silently_shifted(self):
        navigator,joined,goals,covered=self.join([dict(x=2.,y=3.,yaw=0.),station(x=.24)])
        self.assertEqual(covered,0)
        self.assertNotIn(1,goals)
        report=joined['waypoint_reports'][1]
        self.assertEqual(report['status'],'unreachable')
        self.assertEqual(report['requested']['x'],.24)
        self.assertIsNone(report['planned'])
        navigator.app.station_action.assert_not_called()

    def test_unknown_or_occupied_station_has_no_adjusted_endpoint(self):
        _,joined,goals,covered=self.join([dict(x=2.,y=3.,yaw=0.),station(x=.01)])
        self.assertEqual(covered,0)
        self.assertNotIn(1,goals)
        self.assertEqual(joined['waypoint_reports'][1]['status'],'unreachable')

    def test_joined_endpoint_and_per_leg_offsets_are_reported_even_for_transit(self):
        points=[dict(x=2.,y=3.,yaw=0.,type=0),dict(x=.34,y=3.,yaw=0.,type=0)]
        _,joined,goals,covered=self.join(points,pause=True)
        self.assertEqual(covered,1)
        self.assertEqual(joined['goal'],goals[1])
        self.assertTrue(joined['goal_adjustment']['applied'])
        report=joined['waypoint_reports'][1]
        self.assertEqual(report['requested']['x'],.34)
        self.assertEqual(report['planned']['x'],goals[1]['x'])
        self.assertGreater(report['offset_m'],0)
        self.assertLessEqual(report['offset_m'],.4)
        self.assertTrue(report['reason'])

    def test_heading_wrap_and_automatic_yaw_use_the_intended_reference(self):
        point=station(yaw=math.pi-.01)
        report=waypoint_report(0,point,point,[2.,3.,-math.pi+.01])
        self.assertEqual(report['status'],'reached')
        self.assertAlmostEqual(report['actual_yaw_offset_rad'],.02)
        auto=station(yaw_mode='auto')
        plan=dict(x=2.,y=3.,yaw=math.pi/2)
        self.assertEqual(waypoint_report(0,auto,plan,[2.,3.,0.])['status'],'out_of_tolerance')
        self.assertEqual(waypoint_report(0,auto,plan,[2.,3.,math.pi/2])['status'],'reached')
        shifted=dict(plan,x=2.01)
        self.assertEqual(waypoint_report(0,auto,shifted,[2.,3.,math.pi/2])['status'],'out_of_tolerance')
        with self.assertRaises(WaypointMismatch):
            waypoint_report(0,point,point,[math.nan,3.,0.])

    def test_station_location_must_be_newer_than_the_stop_observation(self):
        link=Mock()
        link.record.return_value=dict(monotonic_at=10.,items=dict(Location=0,PosX=2.,PosY=3.,Yaw=0.))
        with patch('time.monotonic',return_value=10.2):
            with self.assertRaises(WaypointMismatch):station_pose(link,10.1)
            self.assertEqual(station_pose(link,9.99),[2.,3.,0.])

    def test_replan_replaces_only_current_report(self):
        nav={}
        for i in range(2):record_waypoint(nav,waypoint_report(i,station(),station()))
        record_waypoint(nav,waypoint_report(1,station(),station(),[2.3,3.,0.]))
        self.assertEqual([r['status'] for r in nav['waypoint_reports']],['planned','out_of_tolerance'])

    def test_pause_applies_only_to_tasks_and_does_not_suppress_transit_collection(self):
        nav=PointNavigator(SimpleNamespace())
        nav.nav=dict(route=dict(points=[dict(type=0),dict(type=1),station(type=0)],
                                options=dict(pause_at_point=True)))
        self.assertEqual([nav._stops_at(i) for i in range(3)],[False,True,True])
        self.assertEqual([nav._pause_at(i) for i in range(3)],[False,True,False])


class GOSWaypointTests(unittest.TestCase):
    def setUp(self):
        # The mission file is a real temporary file. Isolate the Windows ACL
        # command only, keeping the atomic write and read-back under test.
        acl=patch('m20.platform_host.private_file',autospec=True)
        acl.start()
        self.addCleanup(acl.stop)
        fixtures.GOSPatrolTests.setUp(self)

    wait_for=fixtures.GOSPatrolTests.wait_for

    def test_post_braking_position_drift_pauses_before_a_single_sample(self):
        self.request['points']=[station()]
        original=self.link.record
        def changed(kind,command):
            record=original(kind,command)
            if (kind,command)==(1007,2) and self.service.nav.get('phase')=='station_parking':
                record['items']['PosX']+=.25
            return record
        with patch.object(self.link,'record',side_effect=changed):
            self.service.start(self.request)
            result=self.wait_for(lambda s:s.get('stop_confirmed'),timeout=5,pulse=True)
        self.assertEqual((result['phase'],result['completed']),('paused',0),result)
        self.actions.run.assert_not_called()
        report=result['waypoint_reports'][0]
        self.assertEqual(report['status'],'out_of_tolerance')
        self.assertAlmostEqual(report['actual_offset_m'],.25)
        self.assertEqual(result['station_results'],[])

    def test_heading_changed_during_station_action_rejects_result(self):
        self.request['points']=[station()]
        def run(action,guard):
            guard()
            with self.link.lock:self.link.pose[2]+=.3
            return dict(samples=[1],people=1)
        self.actions.run.side_effect=run
        self.service.start(self.request)
        result=self.wait_for(lambda s:s.get('stop_confirmed'),timeout=5,pulse=True)
        self.assertEqual(result['phase'],'paused',result)
        self.assertEqual(result['completed'],0)
        self.assertEqual(result['station_results'],[])
        self.assertAlmostEqual(result['waypoint_reports'][0]['actual_yaw_offset_rad'],.3)

    def test_transit_sample_then_task_pause_progress_and_persisted_reports(self):
        self.request.update(pause_at_point=True,points=[
            station(type=0),dict(x=2.4,y=3.,yaw=0.,type=1),dict(x=2.8,y=3.,yaw=0.,type=1)])
        self.actions.run.return_value=dict(samples=[2],people=2)
        self.service.start(self.request)
        result=self.wait_for(lambda s:s.get('stop_confirmed'),timeout=8,pulse=True)
        self.assertEqual((result['phase'],result['completed']),('paused',2),result)
        self.assertEqual(len(result['station_results']),1)
        self.assertEqual(result['station_results'][0]['index'],0)
        self.assertEqual([r['status'] for r in result['waypoint_reports']],['reached','reached'])
        self.assertEqual(result['waypoint_reports'][0]['type'],0)
        self.service.watchdog.join(1)
        saved=json.loads(self.service.path.read_text())['nav']
        self.assertEqual(saved['waypoint_reports'],result['waypoint_reports'])
