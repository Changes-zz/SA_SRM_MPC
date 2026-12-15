#!/usr/bin/env python3
"""Capture the owned X11 window and timestamp each encoded frame."""
import argparse
import ctypes as C
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np

class XImage(C.Structure):
    _fields_ = [('width', C.c_int), ('height', C.c_int), ('xoffset', C.c_int), ('format', C.c_int), ('data', C.c_void_p), ('byte_order', C.c_int), ('bitmap_unit', C.c_int), ('bitmap_bit_order', C.c_int), ('bitmap_pad', C.c_int), ('depth', C.c_int), ('bytes_per_line', C.c_int), ('bits_per_pixel', C.c_int), ('red_mask', C.c_ulong), ('green_mask', C.c_ulong), ('blue_mask', C.c_ulong)]

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('window'); p.add_argument('dest', type=Path); p.add_argument('--fps', type=float, default=20)
    a = p.parse_args()
    if a.fps <= 0: p.error('fps must be positive')
    a.dest.mkdir(parents=True, exist_ok=True)
    x = C.CDLL('libX11.so.6'); x.XOpenDisplay.restype = C.c_void_p
    d = x.XOpenDisplay(None)
    if not d: raise RuntimeError('Cannot open X display')
    x.XGetGeometry.argtypes = [C.c_void_p, C.c_ulong] + [C.c_void_p] * 7
    x.XGetImage.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_int, C.c_uint, C.c_uint, C.c_ulong, C.c_int]
    x.XGetImage.restype = C.POINTER(XImage); x.XDestroyImage.argtypes = [C.POINTER(XImage)]
    x.XCloseDisplay.argtypes = [C.c_void_p]
    root=C.c_ulong(); xx=C.c_int(); yy=C.c_int(); w=C.c_uint(); h=C.c_uint(); border=C.c_uint(); depth=C.c_uint()
    wid = int(a.window, 16)
    if not x.XGetGeometry(d, wid, *[C.byref(v) for v in (root,xx,yy,w,h,border,depth)]): raise RuntimeError('Cannot get window geometry')
    width, height = w.value // 2 * 2, h.value // 2 * 2
    if not width or not height: raise ValueError('Window too small')
    cmd=['ffmpeg','-y','-hide_banner','-loglevel','warning','-f','rawvideo','-pixel_format','bgr24','-video_size',f'{width}x{height}','-framerate',str(a.fps),'-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(a.dest/'native_rviz.mp4')]
    active = True
    def stop(*_):
        nonlocal active
        active = False
    signal.signal(signal.SIGINT, stop); signal.signal(signal.SIGTERM, stop)
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, start_new_session=True)
    try:
        with (a.dest/'capture_frames.jsonl').open('w', buffering=1) as anchors:
            n=0; start=time.monotonic()
            while active:
                steady=time.monotonic(); wall=time.time()
                im=x.XGetImage(d,wid,0,0,width,height,C.c_ulong(-1).value,2)
                if not im: raise RuntimeError('XGetImage failed')
                try:
                    v=im.contents
                    assert v.bits_per_pixel == 32, 'Only 32 bpp X visuals are supported'
                    if n == 0:
                        info={k:getattr(v,k) for k in ('width','height','depth','bytes_per_line','bits_per_pixel','red_mask','green_mask','blue_mask','byte_order')}
                        info.update(window_width=w.value, window_height=h.value, x=xx.value, y=yy.value)
                        (a.dest/'capture_visual.json').write_text(json.dumps(info,indent=2)+'\n')
                    dtype = '>u4' if v.byte_order else '<u4'
                    pixels=np.frombuffer(C.string_at(v.data,v.bytes_per_line*v.height),dtype=dtype).reshape(v.height,-1)[:,:v.width]
                    channels=[]
                    for mask in (v.blue_mask,v.green_mask,v.red_mask):
                        if not mask: raise ValueError('Invalid X visual mask')
                        shift=(mask & -mask).bit_length()-1; maximum=mask >> shift
                        channels.append((((pixels & mask) >> shift).astype(np.uint64)*255//maximum).astype('uint8'))
                    frame=np.stack(channels,axis=2)
                finally: x.XDestroyImage(im)
                proc.stdin.write(frame.tobytes()); anchors.write(json.dumps(dict(frame=n,steady=steady,wall=wall))+'\n'); n+=1
                time.sleep(max(0.,start+n/a.fps-time.monotonic()))
            anchors.flush(); os.fsync(anchors.fileno())
    finally:
        try: proc.stdin.close()
        finally:
            try: code=proc.wait(timeout=60)
            except subprocess.TimeoutExpired:
                proc.kill(); proc.wait(); raise RuntimeError('ffmpeg failed to finalize')
            x.XCloseDisplay(d)
        if code: raise RuntimeError(f'ffmpeg exited {code}')

if __name__ == '__main__': main()
