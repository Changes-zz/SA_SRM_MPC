"""Real RViz + one crossing UI smoke, screenshots only; never record video."""
from contextlib import ExitStack
from pathlib import Path
import json,os,signal,subprocess,sys,time
import rclpy
from std_msgs.msg import String
from rclpy.qos import QoSProfile,ReliabilityPolicy
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
from record_rviz_scenes import rviz_window

def stop(p):
 for sig,wait in [(signal.SIGINT,10),(signal.SIGTERM,3),(signal.SIGKILL,2)]:
  try:os.killpg(p.pid,sig)
  except ProcessLookupError:return
  try:p.wait(timeout=wait)
  except subprocess.TimeoutExpired:continue
  try:os.killpg(p.pid,0)
  except ProcessLookupError:return

def capture(window,path):
 subprocess.run(['ffmpeg','-nostdin','-v','error','-f','x11grab','-window_id',window,'-draw_mouse','0',
  '-i',os.environ['DISPLAY'],'-frames:v','1','-y',str(path)],check=True,timeout=15)

def main():
 domain,port,locks=allocate(OUT/'session_locks')
 env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',
  GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',ROS_LOG_DIR=str(OUT/'ros'),
  OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
 os.environ.update({k:env[k] for k in ('ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','ROS_LOG_DIR')})
 records=[]
 with ExitStack() as stack:
  for lock in locks:stack.enter_context(lock)
  rclpy.init();stack.callback(rclpy.try_shutdown)
  node=rclpy.create_node('cost_hud_live_observer');stack.callback(node.destroy_node)
  receipt=stack.enter_context((OUT/'hud_receipts.jsonl').open('x'))
  def callback(msg):
   d=json.loads(msg.data);records.append(d);receipt.write(msg.data+'\n');receipt.flush()
  node.create_subscription(String,'/sa_srm_mpc/cost_hud',callback,QoSProfile(depth=20,reliability=ReliabilityPolicy.BEST_EFFORT))
  def start(cmd,name):
   log=stack.enter_context((OUT/f'{name}.log').open('w'))
   p=subprocess.Popen(cmd,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);stack.callback(stop,p);return p
  visual=start(['ros2','launch','sa_srm_mpc_gazebo','lidar_visualization.launch.py','odom_topic:=/ground_truth/odom','rviz:=false'],'visualization')
  rviz=start(['rviz2','-d',str(ROOT/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz'),'--ros-args','-p','use_sim_time:=true'],'rviz')
  begin=time.monotonic();window=None
  while time.monotonic()-begin<30:
   rclpy.spin_once(node,timeout_sec=.1);window=rviz_window(rviz.pid)
   if window:break
   if rviz.poll() is not None:raise RuntimeError('RViz exited')
  assert window,'RViz window missing'
  trial=start([sys.executable,str(ROOT/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),'--output',str(OUT/'crossing'),
   '--scene','scene1','--scenario','crossing','--mode','motion','--seconds','90',
   '--domain',str(domain),'--port',str(port)],'trial')
  snapshot=False;first=None;begin=time.monotonic()
  while trial.poll() is None and time.monotonic()-begin<110:
   rclpy.spin_once(node,timeout_sec=.05)
   if records and first is None:first=time.monotonic()
   if first and not snapshot and time.monotonic()-first>6:
    capture(window,OUT/'rviz_live_hud.png');snapshot=True
   if rviz.poll() is not None:raise RuntimeError('RViz exited; see rviz.log')
  assert trial.poll()==0,'Trial did not close successfully'
  end=time.monotonic()+1.5
  while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
  capture(window,OUT/'rviz_stale_hud.png')
  assert records and snapshot
  assert all(d['valid'] and d['N']==20 and d['T']==2 and abs(sum(d['raw'][k] for k in ('goal','control','risk','slack'))-d['raw']['total'])<1e-6 for d in records)
  outcome=json.loads((OUT/'crossing/outcome.json').read_text());assert outcome['outcome']=='goal_reached'
  (OUT/'smoke_receipt.json').write_text(json.dumps(dict(received=len(records),goal_reached=True,
   only_screenshots=True,domain=domain,port=port,raw_cost_identity_passed=True,
   displayed_topic='/sa_srm_mpc/cost_hud'),indent=2)+'\n')
  print('Live RViz smoke passed',len(records),'messages; reached goal; screenshots saved',flush=True)
if __name__=='__main__':main()
