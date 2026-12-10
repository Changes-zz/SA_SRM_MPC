"""Real native-plugin screenshot; no rendered HUD text or algorithm changes."""
from contextlib import ExitStack
from pathlib import Path
import json,os,signal,subprocess,sys,time,re,ctypes
import rclpy
from std_msgs.msg import String
from rclpy.qos import QoSProfile,ReliabilityPolicy
BASE=Path(__file__).resolve().parent;R=BASE.parents[1]
P=Path(sys.argv[1]).resolve() if len(sys.argv)>1 else BASE
P.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str(R/'tools/scene_video'))
from view_session import allocate
def save(p,x):p.write_text(json.dumps(x,indent=2)+'\n')
def stop(p):
 for sig,limit in [(signal.SIGINT,6),(signal.SIGTERM,3),(signal.SIGKILL,2)]:
  try:os.killpg(p.pid,sig)
  except ProcessLookupError:return
  try:p.wait(timeout=limit)
  except subprocess.TimeoutExpired:continue
  try:os.killpg(p.pid,signal.SIGTERM)
  except ProcessLookupError:pass
  return
def window(pid):
 for line in subprocess.check_output(['xwininfo','-root','-tree'],text=True).splitlines():
  if 'RViz' not in line:continue
  m=re.search(r'(0x[0-9a-f]+)',line);g=re.search(r'(\d+)x(\d+)\+',line)
  if m and g and int(g[1])>1200 and int(g[2])>700:
   s=subprocess.run(['xprop','-id',m[1],'_NET_WM_PID'],capture_output=True,text=True).stdout
   if re.search(r'=\s*'+str(pid)+r'\b',s):return m[1]
def capture(w,path):
 x=ctypes.CDLL('libX11.so.6');x.XOpenDisplay.restype=ctypes.c_void_p;d=x.XOpenDisplay(None)
 x.XRaiseWindow.argtypes=[ctypes.c_void_p,ctypes.c_ulong];x.XFlush.argtypes=[ctypes.c_void_p]
 x.XRaiseWindow(d,int(w,16));x.XFlush(d);time.sleep(.25)
 subprocess.run(['ffmpeg','-y','-hide_banner','-loglevel','error','-f','x11grab','-window_id',w,'-draw_mouse','0','-i',os.environ['DISPLAY'],'-frames:v','1',str(path)],check=True,timeout=15)
def main():
 domain,port,locks=allocate(P/'session_locks')
 env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(P/'ros_live'),GAZEBO_LOG_PATH=str(P/'gazebo'),SA_EXP79_ROOT=str(P))
 os.environ.update({k:env[k] for k in ['ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','ROS_LOG_DIR']})
 messages=[]
 with ExitStack() as stack:
  for l in locks:stack.enter_context(l)
  rclpy.init();stack.callback(rclpy.try_shutdown);n=rclpy.create_node('native_hud_read_only_observer');stack.callback(n.destroy_node)
  log=stack.enter_context((P/'hud_receipts.jsonl').open('x'))
  def cb(msg):
   messages.append(json.loads(msg.data));log.write(msg.data+'\n');log.flush()
  n.create_subscription(String,'/sa_srm_mpc/cost_hud',cb,QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT))
  def start(name,cmd):
   f=stack.enter_context((P/(name+'.log')).open('x'));p=subprocess.Popen(cmd,cwd=R,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);stack.callback(stop,p);return p
  start('visualization',['ros2','launch','sa_srm_mpc_gazebo','lidar_visualization.launch.py','rviz:=false','odom_topic:=/ground_truth/odom','obstacle_height:=0.7'])
  rv=start('rviz',['rviz2','-d',str(R/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz'),'--ros-args','-p','use_sim_time:=true'])
  begin=time.monotonic();w=None
  while time.monotonic()-begin<35:
   rclpy.spin_once(n,timeout_sec=.1);w=window(rv.pid)
   if w:break
   assert rv.poll() is None,'RViz exited'
  assert w,'RViz main window missing';time.sleep(1)
  sim=start('simulation',['ros2','launch','sa_srm_mpc_gazebo','wall_dynamic.launch.py',f'stage1_root:={R}','scenario:=crossing','gui:=false','dry_run:=false','shadow_mode:=false','scan_noise_std:=0.01','scan_delay:=0.05','scan_seed:=330435071',f'trace_path:={P}/controller.jsonl'])
  begin=time.monotonic();captured=False
  while time.monotonic()-begin<35:
   rclpy.spin_once(n,timeout_sec=.04)
   valid=[m for m in messages if m.get('valid') and 'sigma_end' in m and 'theta_end' in m]
   if valid and valid[-1]['stamp']>10.:
    capture(w,P/'rviz_live_hud.png');save(P/'telemetry_before_capture.json',valid[-1]);captured=True;break
   assert sim.poll() is None and rv.poll() is None
  assert captured,'No live endpoints received; inspect simulation.log'
  save(P/'live_smoke_receipt.json',dict(domain=domain,gazebo_port=port,received=len(messages),valid_endpoints=len(valid),screenshot='rviz_live_hud.png',native_plugin=True,postprocessed_text=False,noise_std_m=.01,delay_sim_s=.05,scenario='crossing'))
 print('LIVE SCREENSHOT PASSED',flush=True)
if __name__=='__main__':main()
