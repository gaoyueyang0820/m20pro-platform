"""Bounded, latest-frame-only capture using an existing FFmpeg 6+ binary.

Preview may show concealed frames. Inference requires a clean keyframe and
uninterrupted decoder diagnostics. This cannot detect silent bit corruption.
PPM carries raw RGB, avoiding a second JPEG codec pass.
"""
from dataclasses import dataclass
from functools import lru_cache
import os
import queue
import re
import shutil
import subprocess
import threading
import time


@lru_cache(maxsize=8)
def ffmpeg_major(binary):
    try:
        result=subprocess.run([binary,'-version'],capture_output=True,text=True,timeout=2)
        match=re.search(r'ffmpeg version [nN]?(\d+)\.',result.stdout)
        if result.returncode==0 and match:
            return int(match.group(1))
    except (OSError,subprocess.TimeoutExpired):
        pass
    return 0


@lru_cache(maxsize=2)
def find_ffmpeg(minimum=6):
    candidates=[shutil.which('ffmpeg'),'/opt/homebrew/bin/ffmpeg','/usr/local/bin/ffmpeg']
    try:
        import imageio_ffmpeg
        candidates.append(imageio_ffmpeg.get_ffmpeg_exe())
    except (ImportError,RuntimeError):pass
    for candidate in dict.fromkeys(p for p in candidates if p):
        if not os.path.isfile(candidate) or not os.access(candidate,os.X_OK):continue
        if ffmpeg_major(candidate)>=minimum:
            return candidate
    return None


def capture_command(binary,source,legacy_version=None,*,preview=False):
    if source.startswith('rtsp://'):
        timeout = '-stimeout' if legacy_version==4 else '-timeout'
        inputs = ['-rtsp_transport', 'tcp', timeout, '3500000']
    elif source.startswith(('http://', 'https://')):
        inputs = ['-rw_timeout', '3500000']
    else:
        inputs = ['-re', '-stream_loop', '-1']
    timing = ['-vsync','0'] if legacy_version else ['-fps_mode','passthrough']
    # Keep showinfo last and the output one-to-one. The log level prefix
    # distinguishes HEVC warnings from the per-frame metadata on stderr.
    info='showinfo' if legacy_version else 'showinfo=checksum=0'
    return [binary,'-hide_banner','-loglevel','repeat+level+info','-nostats','-nostdin','-filter_threads','1',
            *inputs,'-err_detect','ignore_err' if preview else 'explode','-threads','1','-i',source,
            '-an','-sn','-dn','-vf',"scale=w='min(800,iw)':h=-2,"+info,'-pix_fmt','rgb24',
            '-c:v','ppm','-threads','1',*timing,
            '-f','image2pipe','-flush_packets','1','pipe:1']


def read_exact(stream,size):
    parts=[];remaining=size
    while remaining:
        chunk=stream.read(remaining)
        if not chunk:raise EOFError('FFmpeg frame ended early')
        parts.append(chunk);remaining-=len(chunk)
    return b''.join(parts)


@dataclass(frozen=True)
class FrameQuality:
    index:int
    kind:str
    usable:bool
    faults:int
    rejected:int
    recoveries:int


class DecodeQuality:
    """Read ordered events from one decoder, before latest-only sampling."""
    frame=re.compile(r'Parsed_showinfo_\d+\s+@.*?\bn:\s*(\d+)\s+pts:\s*(\S+).*?\biskey:([01])\s+type:(\S+)')
    warning=re.compile(r'\[warning\].*(?:invalid|corrupt|missing|discard|dropp|lost|damage|conceal|error|nal[ u]|reference|decode|RTP:)',re.I)

    def __init__(self):
        self.usable=False
        self.issue=False
        self.pts=None
        self.faults=self.rejected=self.recoveries=0

    def observe(self,line):
        if re.search(r'\[(?:error|fatal|panic)\]',line) or self.warning.search(line):
            self.issue=True
        if 'iskey:' not in line:return None
        match=self.frame.search(line)
        if not match:return None
        index,pts,key,kind=match.groups()
        pts=int(pts) if re.fullmatch(r'-?\d+',pts) else None
        if pts is None or self.pts is not None and pts<=self.pts:
            self.issue=True
        self.pts=pts
        if self.issue:
            if self.usable or not self.faults:self.faults+=1
            self.usable=False
        elif key=='1' and kind=='I':
            if not self.usable and self.faults:self.recoveries+=1
            self.usable=True
        self.issue=False
        if not self.usable:self.rejected+=1
        return FrameQuality(int(index),kind,self.usable,self.faults,self.rejected,self.recoveries)


class FFmpegCapture:
    def __init__(self,cv,source,binary,open_timeout=5.,read_timeout=1.2,legacy_version=None,*,preview=False):
        self.cv=cv;self.closed=False;self.frames=queue.Queue(maxsize=1)
        self.done=threading.Event();self.error='';self.read_timeout=read_timeout
        self.first=None;self.last_frame_mono=0.
        self.preview=preview;self.metadata=queue.Queue(maxsize=32);self.last_quality=None
        command=capture_command(binary,source,legacy_version,preview=preview)
        self.process=subprocess.Popen(command,stdin=subprocess.DEVNULL,
                                      stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=65536,
                                      creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0) if os.name=='nt' else 0)
        self.reader=threading.Thread(target=self._read_frames,daemon=True)
        self.errors=threading.Thread(target=self._read_errors,daemon=True)
        self.errors.start();self.reader.start()
        self.first=self._next(open_timeout);self.opened=self.first is not None
        if not self.opened:self.release()

    def _read_errors(self):
        quality=DecodeQuality()
        try:
            while not self.closed:
                raw=self.process.stderr.readline(8192)
                if not raw:return
                line=raw.decode('utf8','replace')
                if '[info]' not in line:
                    self.error=(self.error+line)[-2048:]
                entry=quality.observe(line)
                if entry is not None:
                    try:self.metadata.put_nowait(entry)
                    except queue.Full:
                        self.error='FFmpeg frame metadata overflow'
                        return
        except (OSError,ValueError):pass

    def _read_frames(self):
        index=0
        try:
            while not self.closed:
                magic=self.process.stdout.readline(64)
                if not magic:break
                if magic.strip()!=b'P6':raise ValueError('Unexpected FFmpeg image header')
                width,height=map(int,self.process.stdout.readline(64).split())
                peak=int(self.process.stdout.readline(64))
                if not (0<width<=800 and 0<height and width*height<=4_000_000 and peak==255):
                    raise ValueError('Invalid FFmpeg image dimensions')
                raw=read_exact(self.process.stdout,width*height*3)
                captured=time.monotonic()
                try:quality=self.metadata.get(timeout=.5)
                except queue.Empty:raise ValueError('FFmpeg frame metadata missing') from None
                if quality.index!=index:raise ValueError('FFmpeg frame metadata out of sequence')
                index+=1
                if not self.preview and not quality.usable:continue
                packet=(raw,width,height,captured,quality)
                try:self.frames.put_nowait(packet)
                except queue.Full:
                    try:self.frames.get_nowait()
                    except queue.Empty:pass
                    self.frames.put_nowait(packet)
        except (OSError,ValueError,EOFError) as exc:
            if not self.closed:self.error=(self.error+'\n'+str(exc))[-2048:]
        finally:self.done.set()

    def _next(self,timeout):
        deadline=time.monotonic()+timeout
        while not self.closed:
            try:return self.frames.get(timeout=min(.05,max(0.,deadline-time.monotonic())))
            except queue.Empty:
                if self.done.is_set() or time.monotonic()>=deadline:return None
        return None

    def isOpened(self):return not self.closed and self.opened

    def read(self):
        import numpy as np
        if self.closed:return False,None
        packet=self.first;self.first=None
        try:packet=self.frames.get_nowait()
        except queue.Empty:pass
        if packet is None:packet=self._next(self.read_timeout)
        if packet is None:return False,None
        raw,width,height,self.last_frame_mono,self.last_quality=packet
        rgb=np.frombuffer(raw,dtype=np.uint8).reshape(height,width,3)
        return True,self.cv.cvtColor(rgb,self.cv.COLOR_RGB2BGR)

    def get(self,prop):
        if self.last_quality and prop==getattr(self.cv,'CAP_PROP_FRAME_TYPE',None):
            return ord(self.last_quality.kind) if self.last_quality.kind in ('I','P','B') else 0
        return 0

    def release(self):
        if self.closed:return
        self.closed=True
        if self.process.poll() is None:
            self.process.terminate()
            try:self.process.wait(timeout=.7)
            except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=1)
        self.reader.join(timeout=1);self.errors.join(timeout=1)
        self.process.stdout.close();self.process.stderr.close()
