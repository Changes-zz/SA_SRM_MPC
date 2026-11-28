import ctypes as C,ctypes.util,re,subprocess,sys,time
X=C.CDLL(ctypes.util.find_library('X11'));T=C.CDLL(ctypes.util.find_library('Xtst'))
X.XOpenDisplay.argtypes=[C.c_char_p];X.XOpenDisplay.restype=C.c_void_p
d=X.XOpenDisplay(None)
if not d:raise RuntimeError('X display unavailable')
X.XDefaultRootWindow.argtypes=[C.c_void_p];X.XDefaultRootWindow.restype=C.c_ulong
root=X.XDefaultRootWindow(d)
X.XInternAtom.argtypes=[C.c_void_p,C.c_char_p,C.c_int];X.XInternAtom.restype=C.c_ulong
X.XSendEvent.argtypes=[C.c_void_p,C.c_ulong,C.c_int,C.c_long,C.c_void_p]
X.XFlush.argtypes=[C.c_void_p]
X.XRaiseWindow.argtypes=[C.c_void_p,C.c_ulong]
X.XKeysymToKeycode.argtypes=[C.c_void_p,C.c_ulong];X.XKeysymToKeycode.restype=C.c_uint
X.XStringToKeysym.argtypes=[C.c_char_p];X.XStringToKeysym.restype=C.c_ulong
T.XTestFakeMotionEvent.argtypes=[C.c_void_p,C.c_int,C.c_int,C.c_int,C.c_ulong]
T.XTestFakeButtonEvent.argtypes=[C.c_void_p,C.c_uint,C.c_int,C.c_ulong]
T.XTestFakeKeyEvent.argtypes=[C.c_void_p,C.c_uint,C.c_int,C.c_ulong]
class Msg(C.Structure):
 _fields_=[('type',C.c_int),('serial',C.c_ulong),('send_event',C.c_int),('display',C.c_void_p),('window',C.c_ulong),('message_type',C.c_ulong),('format',C.c_int),('data',C.c_long*5)]
class Event(C.Union):_fields_=[('m',Msg),('pad',C.c_long*24)]
def atom(s):return X.XInternAtom(d,s.encode(),0)
def msg(win,name,vals):
 e=Event();e.m.type=33;e.m.display=d;e.m.window=win;e.m.message_type=atom(name);e.m.format=32
 for i,v in enumerate(vals):e.m.data[i]=v
 X.XSendEvent(d,root,0,(1<<20)|(1<<19),C.byref(e));X.XFlush(d)
def windows():
 text=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
 g=re.search(r'(0x[0-9a-f]+) "Gazebo"',text)
 r=re.search(r'(0x[0-9a-f]+) "[^\n]* - RViz"',text)
 return int(g[1],16) if g else None,int(r[1],16) if r else None
def layout():
 g,r=windows()
 for w,(x,y,width,height) in ((g,(70,75,1350,1450)),(r,(1430,75,1060,1450))):
  if not w:continue
  msg(w,'_NET_WM_STATE',[0,atom('_NET_WM_STATE_MAXIMIZED_VERT'),atom('_NET_WM_STATE_MAXIMIZED_HORZ'),1,0]);time.sleep(.3)
  msg(w,'_NET_MOVERESIZE_WINDOW',[(0xf<<8)|(2<<12),x,y,width,height]);X.XRaiseWindow(d,w)
 X.XFlush(d)
 print('gazebo',hex(g) if g else None,'rviz',hex(r) if r else None)
def motion(x,y):T.XTestFakeMotionEvent(d,-1,int(x),int(y),0);X.XFlush(d)
def button(b,on):T.XTestFakeButtonEvent(d,b,int(on),0);X.XFlush(d)
def click(x,y,b=1):motion(x,y);button(b,1);button(b,0);time.sleep(.15)
def key(name,on):
 code=X.XKeysymToKeycode(d,X.XStringToKeysym(name.encode()));T.XTestFakeKeyEvent(d,code,on,0);X.XFlush(d)
if __name__=='__main__':
 if sys.argv[1]=='layout':layout()
 elif sys.argv[1]=='click':click(*map(int,sys.argv[2:]))
 elif sys.argv[1]=='scroll':
  x,y,n=map(int,sys.argv[2:]);motion(x,y)
  for _ in range(abs(n)):button(4 if n>0 else 5,1);button(4 if n>0 else 5,0);time.sleep(.05)
 elif sys.argv[1]=='drag':
  x,y,x2,y2,b=map(int,sys.argv[2:]);motion(x,y);button(b,1)
  for i in range(1,31):motion(x+(x2-x)*i/30,y+(y2-y)*i/30);time.sleep(.01)
  button(b,0)
 elif sys.argv[1]=='key':
  for name in sys.argv[2:]:key(name,1)
  for name in reversed(sys.argv[2:]):key(name,0)

def text(value):
    for ch in value:
        name={'-':'minus','.':'period'}.get(ch,ch)
        key(name,1);key(name,0)

def edit(x,y,value):
    click(x,y);click(x,y)
    key('Control_L',1);key('a',1);key('a',0);key('Control_L',0)
    text(value);key('Return',1);key('Return',0);time.sleep(.15)
