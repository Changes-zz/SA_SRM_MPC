"""Capture only the owned X11 RViz window (also supports 30-bit X visuals)."""
import ctypes as C,os,sys,time,json,signal,subprocess
import numpy as np
P=__import__('pathlib').Path(sys.argv[2]);wid=int(sys.argv[1],16)
class XImage(C.Structure):
 _fields_=[('width',C.c_int),('height',C.c_int),('xoffset',C.c_int),('format',C.c_int),('data',C.c_void_p),('byte_order',C.c_int),('bitmap_unit',C.c_int),('bitmap_bit_order',C.c_int),('bitmap_pad',C.c_int),('depth',C.c_int),('bytes_per_line',C.c_int),('bits_per_pixel',C.c_int),('red_mask',C.c_ulong),('green_mask',C.c_ulong),('blue_mask',C.c_ulong)]
x=C.CDLL('libX11.so.6');x.XOpenDisplay.restype=C.c_void_p;d=x.XOpenDisplay(None);assert d
x.XGetGeometry.argtypes=[C.c_void_p,C.c_ulong,*([C.c_void_p]*7)]
root=C.c_ulong();xx=C.c_int();yy=C.c_int();w=C.c_uint();h=C.c_uint();border=C.c_uint();depth=C.c_uint()
x.XGetGeometry(d,wid,*[C.byref(v) for v in [root,xx,yy,w,h,border,depth]])
x.XGetImage.argtypes=[C.c_void_p,C.c_ulong,C.c_int,C.c_int,C.c_uint,C.c_uint,C.c_ulong,C.c_int];x.XGetImage.restype=C.POINTER(XImage)
x.XDestroyImage.argtypes=[C.POINTER(XImage)]
cmd=['ffmpeg','-y','-hide_banner','-loglevel','warning','-f','rawvideo','-pixel_format','bgr24','-video_size',f'{w.value}x{h.value}','-framerate','20','-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18','-pix_fmt','yuv420p',str(P/'native_rviz.mp4')]
proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,start_new_session=True);active=True
def finish(*_):
 global active
 active=False
signal.signal(signal.SIGINT,finish);signal.signal(signal.SIGTERM,finish)
anchors=(P/'capture_frames.jsonl').open('x',buffering=1);n=0;start=time.monotonic()
try:
 while active:
  a=time.monotonic();wall=time.time();im=x.XGetImage(d,wid,0,0,w.value,h.value,0xffffffffffffffff,2)
  assert im;v=im.contents
  if n==0:
   (P/'capture_visual.json').write_text(json.dumps({k:getattr(v,k) for k in ['width','height','depth','bytes_per_line','bits_per_pixel','red_mask','green_mask','blue_mask']},indent=2))
  arr=np.frombuffer(C.string_at(v.data,v.bytes_per_line*v.height),dtype='<u4').reshape(v.height,-1)[:,:v.width]
  channels=[]
  for mask in [v.blue_mask,v.green_mask,v.red_mask]:
   shift=(mask&-mask).bit_length()-1;maximum=mask>>shift
   channels.append((((arr&mask)>>shift)*255//maximum).astype('uint8'))
  frame=np.stack(channels,axis=2);x.XDestroyImage(im)
  proc.stdin.write(frame.tobytes());anchors.write(json.dumps(dict(frame=n,steady=a,wall=wall))+'\n');n+=1
  time.sleep(max(0.,start+n/20-time.monotonic()))
finally:
 anchors.close();proc.stdin.close();proc.wait(timeout=30)
