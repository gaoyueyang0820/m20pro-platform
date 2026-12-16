"""Strict capture regression using a local generated clip or fake child processes."""
import hashlib
from pathlib import Path
import subprocess
import tempfile
import io,sys,time,unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from m20.ffmpeg_capture import DecodeQuality,FFmpegCapture,capture_command,find_ffmpeg,read_exact
try:import cv2
except ImportError:cv2=None
ROOT=Path(__file__).resolve().parents[1]

class CaptureContractTests(unittest.TestCase):
    def test_strict_options_and_raw_color_output_do_not_add_a_jpeg_decoder(self):
        args=capture_command('/fixture/ffmpeg','rtsp://127.0.0.1:8554/video1')
        self.assertEqual(args[args.index('-err_detect')+1],'explode')
        self.assertEqual(args[args.index('-c:v')+1],'ppm')
        self.assertEqual(args[args.index('-rtsp_transport')+1],'tcp')
        self.assertEqual(args[args.index('-fps_mode')+1],'passthrough')
        self.assertIn('showinfo',args[args.index('-vf')+1])
        preview=capture_command('/fixture/ffmpeg','rtsp://127.0.0.1:8554/video1',preview=True)
        self.assertEqual(preview[preview.index('-err_detect')+1],'ignore_err')
        self.assertIn('level+info',preview[preview.index('-loglevel')+1])
        legacy=capture_command('/fixture/ffmpeg','rtsp://127.0.0.1:8554/video1',legacy_version=4)
        self.assertIn('-stimeout',legacy);self.assertIn('-vsync',legacy)
        self.assertEqual(legacy[legacy.index('-err_detect')+1],'explode')

    def test_warning_rejects_reference_chain_until_clean_keyframe(self):
        tracker=DecodeQuality()
        def frame(index,kind,key,pts=None):
            return tracker.observe('[Parsed_showinfo_1 @ 0x123] [info] n: %d pts: %s pts_time:0 iskey:%d type:%s' %
                                   (index,index if pts is None else pts,key,kind))
        self.assertFalse(frame(0,'P',0).usable)
        self.assertTrue(frame(1,'I',1).usable)
        tracker.observe('[hevc @ 0x321] [warning] Skipping invalid undecodable NALU: 1')
        self.assertFalse(frame(2,'P',0).usable)
        self.assertFalse(frame(3,'I',0).usable)
        self.assertFalse(frame(4,'B',0).usable)
        recovered=frame(5,'I',1)
        self.assertTrue(recovered.usable)
        self.assertEqual((recovered.faults,recovered.rejected,recovered.recoveries),(1,4,1))
        self.assertFalse(frame(6,'P',0,pts=5).usable)
        self.assertFalse(frame(7,'P',0,pts=4).usable)
        tracker.observe('[hevc @ 0x321] [error] missing reference')
        self.assertFalse(frame(8,'I',1).usable)
        self.assertTrue(frame(9,'I',1).usable)
    def test_short_payload_is_rejected(self):
        with self.assertRaises(EOFError):read_exact(io.BytesIO(b'abc'),4)
        self.assertEqual(read_exact(io.BytesIO(b'abc'),3),b'abc')

@unittest.skipUnless(cv2,'OpenCV not installed')
class CaptureLifecycleTests(unittest.TestCase):
    def test_open_timeout_terminates_child_and_both_pipe_threads(self):
        with patch('m20.ffmpeg_capture.capture_command',return_value=[sys.executable,'-c','import time;time.sleep(30)']):
            cap=FFmpegCapture(cv2,'fixture','unused',open_timeout=.1)
        self.assertFalse(cap.isOpened());self.assertIsNotNone(cap.process.poll())
        self.assertFalse(cap.reader.is_alive());self.assertFalse(cap.errors.is_alive())
        cap.release()  # Idempotent cleanup.
    def test_invalid_image_header_is_bounded_and_releases_process(self):
        child="import sys,time;sys.stdout.buffer.write(b'P6\\n99999999 99999999\\n255\\n');sys.stdout.flush();time.sleep(30)"
        with patch('m20.ffmpeg_capture.capture_command',return_value=[sys.executable,'-c',child]):cap=FFmpegCapture(cv2,'fixture','unused',open_timeout=.5)
        self.assertFalse(cap.isOpened());self.assertIsNotNone(cap.process.poll());self.assertIn('dimensions',cap.error)
    def test_local_hevc_is_color_and_slow_consumers_receive_latest_only(self):
        if not find_ffmpeg():self.skipTest('FFmpeg 6+ not installed')
        cap=FFmpegCapture(cv2,str(ROOT/'tests/fixtures/video/camera-codec-fixture.mp4'),find_ffmpeg())
        try:
            self.assertTrue(cap.isOpened(),cap.error);ok,frame=cap.read();self.assertTrue(ok)
            self.assertEqual(frame.shape,(600,800,3));self.assertGreater(float(frame.std()),10)
            self.assertTrue(cap.isOpened());time.sleep(.35);ok,frame=cap.read()
            self.assertTrue(ok);self.assertLess(time.monotonic()-cap.last_frame_mono,.2);self.assertLessEqual(cap.frames.qsize(),1)
        finally:cap.release()
        self.assertIsNotNone(cap.process.poll());self.assertFalse(cap.reader.is_alive());self.assertFalse(cap.errors.is_alive())

    def test_local_corruption_and_recovery_against_clean_frame_hashes(self):
        binary=find_ffmpeg()
        if not binary:self.skipTest('FFmpeg 6+ not installed')
        source=ROOT/'tests/fixtures/video/camera-codec-fixture.mp4'
        data=source.read_bytes()
        # Non-key sample offsets 5, 20, 44 from ffprobe on this synthetic clip.
        self.assertEqual(hashlib.sha256(data).hexdigest(),'001168a3d431bbf800d45fde13a4dc0328e8e80a5758ad8c2bf73b5bb28da418')
        def decode(path,preview):
            args=capture_command(binary,str(path),preview=preview)
            args.remove('-re')
            args[args.index('-stream_loop')+1]='1'
            args[args.index('-f'):]=['-frames:v','100','-f','framemd5','pipe:1']
            process=subprocess.run(args,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=20)
            rows=[line.split(',') for line in process.stdout.splitlines() if line and not line.startswith('#')]
            quality=DecodeQuality()
            frames=[entry for line in process.stderr.splitlines() if (entry:=quality.observe(line))]
            self.assertGreaterEqual(len(frames),len(rows))
            self.assertGreater(len(rows),50)
            return {int(row[2]):(row[-1].strip(),frames[i]) for i,row in enumerate(rows)}
        baseline=decode(source,False)
        self.assertTrue(all(q.usable for _,q in baseline.values()))
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'synthetic.mp4'
            for at,start,size in [(5,79363,13567),(20,281028,12699),(44,618259,14825)]:
                for partial in (False,True):
                    offset=start+size//2 if partial else start
                    path.write_bytes(data[:offset]+bytes(start+size-offset)+data[start+size:])
                    for preview in (False,True):
                        with self.subTest(sample=at,partial=partial,preview=preview):
                            frames=decode(path,preview)
                            accepted={pts:digest for pts,(digest,q) in frames.items() if q.usable}
                            self.assertTrue(any(pts<at for pts in accepted))
                            self.assertTrue(any(pts>=at+1 and pts<100 for pts in accepted))
                            self.assertTrue(any(q.faults and q.recoveries for _,q in frames.values()))
                            self.assertFalse(any(at<=pts<((at//30)+1)*30 for pts in accepted))
                            for pts,digest in accepted.items():
                                if pts in baseline:self.assertEqual(digest,baseline[pts][0],pts)

if __name__=='__main__':unittest.main()
