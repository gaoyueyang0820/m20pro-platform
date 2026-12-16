"""No RTSP: simulate concealed predictive frames during decoder startup."""
import sys,threading,time,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from m20.camera_streams import CameraFeed,Cameras,decoded_frame_type
from m20.ffmpeg_capture import FrameQuality

class Decoder:
    CAP_FFMPEG=1;CAP_PROP_OPEN_TIMEOUT_MSEC=2;CAP_PROP_READ_TIMEOUT_MSEC=3
    CAP_PROP_FRAME_TYPE=69;IMWRITE_JPEG_QUALITY=4
    def __init__(self,metadata=True):self.ready=threading.Event();self.opens=0;self.reads=0;self.metadata=metadata
    def VideoCapture(self,*args):
        self.opens+=1;self.ready.clear();decoder=self
        class Capture:
            emitted_i=False;kind='P'
            def isOpened(self):return True
            def read(self):
                time.sleep(.01);decoder.reads+=1
                self.kind=('P' if self.emitted_i else 'I') if decoder.ready.is_set() else ('P' if decoder.reads%2 else 'B')
                if self.kind=='I':self.emitted_i=True
                class Frame:shape=(2,4,3)
                frame=Frame();frame.content=b'valid' if self.emitted_i else b'concealed-gray'
                return True,frame
            def get(self,prop):return ord(self.kind) if decoder.metadata else 0
            def release(self):pass
        return Capture()
    def imencode(self,extension,frame,params):
        class Encoded:
            def tobytes(self):return frame.content
        return True,Encoded()

class FrameSyncTests(unittest.TestCase):
    def wait_for(self,test):
        end=time.monotonic()+1
        while not test() and time.monotonic()<end:time.sleep(.01)
        self.assertTrue(test())
    def test_predictive_gray_frames_are_not_published_until_intra_frame(self):
        decoder=Decoder();pool=Cameras(decoder,lambda:'127.0.0.1');feed=pool.get('front')
        try:
            feed.subscribe();self.wait_for(lambda:decoder.reads>=4)
            self.assertIsNone(feed.read(timeout=.03));s=feed.status()
            self.assertFalse(s['fresh']);self.assertTrue(s['awaiting_keyframe']);self.assertEqual(s['state'],'waiting_keyframe')
            self.assertGreaterEqual(s['startup_frames_discarded'],4);self.assertIn('等待完整视频帧',s['error'])
            decoder.ready.set();self.assertEqual(feed.read(timeout=1)[1],b'valid')
            self.assertTrue(feed.status()['fresh']);self.assertFalse(feed.status()['awaiting_keyframe'])
            self.assertIsNone(feed.status()['error'])
        finally:pool.close()
    def test_every_reconnect_requires_its_own_intra_frame(self):
        decoder=Decoder();pool=Cameras(decoder,lambda:'127.0.0.1');feed=pool.get('front')
        try:
            feed.subscribe();self.wait_for(lambda:decoder.reads>0);decoder.ready.set();old=feed.read(timeout=1)[0]
            feed.reconnect();self.wait_for(lambda:decoder.opens==2 and feed.status()['awaiting_keyframe'])
            self.assertIsNone(feed.read(after=old,timeout=.04));decoder.ready.set()
            new=feed.read(after=old,timeout=1);self.assertGreater(new[0],old);self.assertEqual(new[1],b'valid')
        finally:pool.close()
    def test_unknown_frame_metadata_keeps_legacy_decoder_usable(self):
        decoder=Decoder(metadata=False);pool=Cameras(decoder,lambda:'127.0.0.1');feed=pool.get('front')
        try:
            feed.subscribe();self.assertIsNotNone(feed.read(timeout=1));self.assertFalse(feed.status()['frame_type_supported'])
            self.assertFalse(feed.status()['awaiting_keyframe'])
            self.assertEqual(feed.status()['quality'],'unknown')
            self.assertFalse(feed.status()['perception_ready'])
            self.assertIsNone(feed.read_perception(-1,.03))
            self.assertIsNone(feed.read_raw(-1,.03))
        finally:pool.close()

    def test_shared_preview_uses_damaged_frames_but_inference_waits_for_resync(self):
        import queue
        from types import SimpleNamespace as NS
        pending=queue.Queue()
        class Capture:
            def isOpened(self):return True
            def read(self):
                try:item=pending.get(timeout=2)
                except queue.Empty:return False,None
                if item is None:return False,None
                self.last_quality,content=item
                return True,NS(shape=(2,4,3),content=content)
            def get(self,prop):return ord(self.last_quality.kind)
            def release(self):pass
        feed=CameraFeed(Decoder(),'camera','front',open_capture=Capture)
        try:
            feed.subscribe()
            pending.put((FrameQuality(0,'I',True,0,0,0),b'clean'))
            stamp,jpeg=feed.read_perception(-1,1)
            self.assertTrue(stamp.current(1.));self.assertEqual(jpeg,b'clean')
            pending.put((FrameQuality(1,'P',False,1,1,0),b'concealed'))
            seq,jpeg=feed.read(stamp.sequence,1)
            self.assertEqual(jpeg,b'concealed')
            self.assertFalse(stamp.current(1.))
            self.assertTrue(feed.status()['fresh']);self.assertFalse(feed.status()['perception_ready'])
            self.assertIsNone(feed.read_perception(-1,.02))
            self.assertIsNone(feed.read_raw(-1,.02))
            pending.put((FrameQuality(4,'I',True,1,3,1),b'recovered'))
            restored,jpeg=feed.read_perception(seq,1)
            self.assertTrue(restored.current(1.));self.assertEqual(jpeg,b'recovered')
            self.assertFalse(stamp.current(1.))
            status=feed.status()
            self.assertEqual((status['quality_faults'],status['quarantined_frames'],status['quality_recoveries']),(1,3,1))
        finally:
            feed.close();pending.put(None)
    def test_predictive_only_decoder_automatically_reopens_and_recovers_both_views(self):
        from unittest.mock import patch
        class RecoveringDecoder(Decoder):
            def VideoCapture(self,*args):
                capture=super().VideoCapture(*args)
                if self.opens>=2:self.ready.set()
                return capture
        for view in ['front','rear']:
            with self.subTest(view=view),patch('m20.camera_streams.MAX_KEYFRAME_WAIT',.06):
                decoder=RecoveringDecoder();pool=Cameras(decoder,lambda:'127.0.0.1');feed=pool.get(view)
                try:
                    feed.subscribe();packet=feed.read(timeout=2)
                    self.assertIsNotNone(packet);self.assertEqual(packet[1],b'valid')
                    self.assertEqual(decoder.opens,2);self.assertGreater(feed.status()['startup_frames_discarded'],0)
                    self.assertEqual(feed.status()['reconnects'],1);self.assertFalse(feed.status()['awaiting_keyframe'])
                finally:pool.close()

    def test_property_is_read_only_and_only_known_ascii_types_are_used(self):
        class Capture:
            def get(self,prop):return 63
        self.assertIsNone(decoded_frame_type(Decoder(),Capture()))
        self.assertIsNone(decoded_frame_type(object(),Capture()))

if __name__=='__main__':unittest.main()
