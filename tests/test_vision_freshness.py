"""Offline perception clocks, source ownership and invalidation under inference."""
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from m20.autonomy_runtime import PersonVision
from m20.camera_streams import CameraFeed, FrameStamp
from m20.desktop_patrol_counts import SharedPeopleSampler
from m20.task_collectors import PeopleSampler
from m20.people_counting import PeopleCounter
from m20.ppe_runtime import PPESources


class VisionClockTests(unittest.TestCase):
    def setUp(self):
        self.app=NS(demo=False,store=NS(value={}))
        self.feed=CameraFeed(None,'camera','front')
        self.feed.generation=1
        self.feed.usable=True
        self.vision=PersonVision(self.app)
        self.vision.row['enabled']=True
        clock=patch('time.monotonic',return_value=100.)
        self.now=clock.start()
        self.addCleanup(clock.stop)

    def stamp(self,seq=1,at=100.):
        return FrameStamp(self.feed,self.feed.generation,self.feed.epoch,seq,at)

    def publish(self,stamp,token=None):
        self.vision._publish(token or self.vision.quit,stamp,b'jpeg',[dict(box=[.2,.2,.4,.8],confidence=.9)])
        return self.vision.snapshot(image=True)

    def test_people_frames_match_both_camera_and_current_counting_session(self):
        counter=PeopleCounter(self.app)
        counter.enabled=True
        counter.camera='rear'
        counter.session_started=12.5
        counter.jpeg=b'frame'
        counter.sequence=7
        counter.stamp=self.stamp()
        self.assertIsNone(counter.frame(camera='front',session_started=12.5,timeout=0))
        self.assertIsNone(counter.frame(camera='rear',session_started=10.,timeout=0))
        self.assertEqual(counter.frame(camera='rear',session_started=12.5,timeout=0)[:2],(7,b'frame'))
        self.assertEqual(counter.frame(timeout=0)[1],b'frame')

    def test_counter_rechecks_source_after_waking_from_wait(self):
        counter=PeopleCounter(self.app)
        counter.enabled=True
        counter.camera='front'
        counter.session_started=5.
        def swap(timeout):
            counter.camera='rear'
            counter.session_started=8.
            counter.stamp=self.stamp()
            counter.jpeg=b'different view'
        with patch.object(counter.condition,'wait',side_effect=swap):
            self.assertIsNone(counter.frame(camera='front',session_started=5.))

    def test_ppe_summary_exposes_class_counts_separately_for_both_cameras(self):
        sources=PPESources(self.app)
        def feed(n):
            return NS(status=lambda:dict(enabled=True,fresh=True,events=[],det_count=n,counts={'NO-Hardhat':n}))
        sources.workers={'front':feed(1),'rear':feed(2)}
        summary=sources.status()
        self.assertEqual(summary['det_count'],3)
        self.assertEqual(summary['cameras']['front']['counts']['NO-Hardhat'],1)
        self.assertEqual(summary['cameras']['rear']['counts']['NO-Hardhat'],2)

    def test_system_clock_changes_cannot_change_selection_or_extend_deadline(self):
        row=self.publish(self.stamp())
        self.assertTrue(row['fresh'])
        for wall in (99.,1e12):
            with patch('time.time',return_value=wall):
                self.now.return_value=100.4
                self.assertAlmostEqual(self.vision.snapshot()['age'],.4)
                self.assertTrue(self.vision.selected(row['sequence']))
        self.now.return_value=100.65
        expired=self.vision.snapshot(image=True)
        self.assertFalse(expired['fresh'])
        self.assertNotIn('image',expired)
        self.assertEqual(expired['detections'],[])
        with self.assertRaises(ValueError):self.vision.selected(row['sequence'])

    def test_future_stale_duplicate_and_reordered_frames_are_never_published(self):
        self.assertFalse(self.publish(self.stamp(1,101.))['fresh'])
        self.assertFalse(self.publish(self.stamp(2,99.))['fresh'])
        row=self.publish(self.stamp(3))
        self.now.return_value=100.1
        for stamp in (self.stamp(2,100.1),self.stamp(3,100.1),self.stamp(4,100.)):
            self.assertEqual(self.publish(stamp)['sequence'],row['sequence'])
        self.assertAlmostEqual(self.vision.snapshot()['age'],.1)
        self.now.return_value=101.
        self.assertFalse(self.publish(self.stamp(5,100.2))['fresh'])

    def test_reconnect_during_inference_and_source_sequence_reuse_require_reselection(self):
        old=self.publish(self.stamp())
        late=self.stamp(2)
        self.feed.reconnect()
        self.assertFalse(self.vision.snapshot()['fresh'])
        self.feed.usable=True
        self.assertFalse(self.publish(late)['fresh'])
        row=self.publish(self.stamp())
        self.assertTrue(row['fresh'])
        self.assertNotEqual(row['sequence'],old['sequence'])
        self.assertNotEqual(row['generation'],old['generation'])
        with self.assertRaises(ValueError):self.vision.selected(old['sequence'])
        self.assertTrue(self.vision.selected(row['sequence']))
        self.feed.close()
        self.assertFalse(self.vision.current(row['generation']))

    def test_stop_then_restart_drops_previous_worker_result_even_for_same_source(self):
        old_token=self.vision.quit
        old=self.publish(self.stamp())
        self.vision.stop()
        self.vision.quit=threading.Event()
        self.vision.row['enabled']=True
        self.assertFalse(self.publish(self.stamp(2),old_token)['fresh'])
        row=self.publish(self.stamp(2))
        self.assertNotEqual(row['generation'],old['generation'])
        with self.assertRaises(ValueError):self.vision.selected(old['sequence'])

    def test_preview_only_frame_and_negative_age_are_not_available_to_inference(self):
        feed=self.feed
        feed.usable=False
        feed.jpeg=b'preview';feed.frame_mono=100.;feed.sequence=3;feed.at=10.
        feed.raw=(3,object(),10.,100.,feed.epoch)
        self.assertEqual(feed.read(timeout=0),(3,b'preview'))
        self.assertIsNone(feed.read_perception(-1,0))
        self.assertIsNone(feed.read_raw(-1,0))
        feed.usable=True
        self.assertTrue(feed.read_perception(-1,0)[0].current(.65))
        self.assertEqual(feed.read_raw(-1,0)[0],3)
        self.now.return_value=99.
        self.assertIsNone(feed.read(timeout=0))
        self.assertIsNone(feed.read_raw(-1,0))
        self.assertFalse(feed.status()['fresh'])

    def test_both_patrol_samplers_discard_results_after_source_change(self):
        for sampler_type in (PeopleSampler,SharedPeopleSampler):
            with self.subTest(sampler=sampler_type):
                feed=self.feed
                feed.usable=True
                feed.raw=(1,object(),10.,100.,feed.epoch)
                sampler=sampler_type.__new__(sampler_type)
                sampler.sequence=-1
                sampler.feed=feed
                def inference(*args,**kwargs):
                    feed.reconnect()
                    self.now.return_value+=4.
                    return 123
                sampler.source=sampler.actions=NS(count_people=inference)
                self.now.return_value=100.
                if sampler_type is PeopleSampler:
                    with self.assertRaises(ValueError):sampler.sample()
                else:
                    result=sampler.sample(lambda:False)
                    self.assertIn('error',result)
                    self.assertNotIn('values',result)
