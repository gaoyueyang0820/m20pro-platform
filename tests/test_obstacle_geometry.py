"""Synthetic 20 cm local measurements, no sensors or device access."""
import math
import unittest

import numpy as np

from m20.autonomy_core import clearance, disk
from m20.live_traversability import LiveTraversability
from m20.local_trajectory import LocalSurface
from m20.obstacle_geometry import precise_bounds
from m20.point_navigation import simulated_scan
from m20.start_pose_recovery import _Geometry
from test_navigation_planning_v3 import image_room, planner


def scene():
    pose = [3., 3., 0.]
    obstacles = [(3,0),(0,5)]
    floor = [p for p in disk(3) if p not in obstacles]
    return dict(geometry_version=2, resolution=.2, protocol=1, frame_id='base_link', pose_frame_id='map',
                stamp=10., pose_stamp=10., age=.05, pose=pose, floor=floor, measured_floor=floor,
                obstacles=obstacles, obstacle_bounds=[[.6,0.,.6,0.],[0.,1.,0.,1.]])


class ObstacleGeometryTests(unittest.TestCase):
    def setUp(self):
        self.scan=scene()
        free=np.ones((60,60),bool)
        self.live=LiveTraversability(free,~free,.1,[0.,0.,0.])
        self.loc=dict(normal=True,pose=self.scan['pose'],confidence=.99,age=.05)

    def test_wrong_cell_order_units_or_truncation_keep_blocking_in_all_consumers(self):
        self.assertFalse(clearance(self.scan,.1,0.)[0])
        second=self.scan['obstacle_bounds'][1]
        for boxes in ([second,self.scan['obstacle_bounds'][0]], [[2.,2.,2.01,2.01],second],
                      [[600,0,600,0],second], [[.6,0.,math.inf,0.],second], [[],second],
                      [[.6,0,.59,0],second], [[.6,0,.6,0],[]], [[.6,0,.6,0,0,1,0,1]], None):
            with self.subTest(boxes=boxes):
                row=dict(self.scan,obstacle_bounds=boxes)
                self.assertFalse(LocalSurface.cached(row).precise)
                self.assertIsNone(self.live._precise_bounds(row))
                self.assertFalse(clearance(row,.1,0.)[0])
                blocked,_=self.live._project_blocks(row,row['pose'],.2)
                self.assertIn(self.live.cell(3.6,3.),blocked)
                geometry=_Geometry(planner(image_room(80,80)),row['pose'],row,1.,True)
                self.assertFalse(geometry.precise)
                self.assertFalse(geometry.obstacle_cells & geometry.floor)

    def test_rounding_edges_single_points_and_legacy_cells(self):
        for left,right,expected in ((.6,.6,True),(.5,.7,True),(.49995,.70005,True),
                                    (.4999,.7001,False)):
            row=dict(self.scan,obstacles=[(3,0)],obstacle_bounds=[[left,0.,right,0.]])
            self.assertEqual(precise_bounds(row) is not None,expected)
        legacy=dict(self.scan,geometry_version=1)
        self.assertFalse(LocalSurface(legacy).precise)
        self.assertFalse(clearance(legacy,.1,0.)[0])

    def test_uninterpretable_geometry_cannot_use_cached_surface_or_overlay(self):
        self.assertTrue(LocalSurface.cached(self.scan).precise)
        for change in (dict(resolution=.15),dict(resolution=math.nan),dict(obstacles=[(3.,0),(0,5)]),
                       dict(obstacles=[(True,0)]),dict(obstacles=[[3]]),dict(frame_id='map'),
                       dict(measured_floor=[[1,'0']])):
            row=dict(self.scan,**change)
            with self.subTest(change=change):
                with self.assertRaises(ValueError):
                    LocalSurface.cached(row)
                self.assertFalse(clearance(row,.1,0.)[0])
                self.assertFalse(self.live.update(row,self.loc)['accepted'])
                self.assertFalse(self.live.free_cells)

    def test_simulated_rotated_pixels_split_at_sensor_cell_edges(self):
        room=planner(image_room(80,80))
        for angle in (0.,.23,-1.25,math.pi/2):
            measured=simulated_scan(room,[1.,1.,angle])
            self.assertTrue(measured['obstacles'])
            self.assertIsNotNone(precise_bounds(measured))
