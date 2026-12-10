"""Clearly labelled UI fixture: exercise native parser/SAT/red/stale, no control."""
import os,sys,time,json,subprocess,yaml,threading
from pathlib import Path
import rclpy
from std_msgs.msg import String
from rclpy.qos import QoSProfile,ReliabilityPolicy
from sa_srm_mpc_ros.cost_hud import cost_hud_json
from live_smoke import stop,window,capture
P=Path(__file__).resolve().parent;R=P.parents[1]
sys.path.insert(0,str(R/'tools/scene_video'))
from view_session import allocate
domain,port,locks=allocate(P/'session_locks')
env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(P/'ros_contract'),SA_EXP79_ROOT=str(P))
os.environ.update({k:env[k] for k in ['ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','ROS_LOG_DIR']})
rv=yaml.safe_load((R/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz').read_text())
for d in rv['Visualization Manager']['Displays']:
 if d['Class']=='sa_srm_mpc_rviz/CostHUD':d['Topic']='/hud_contract_fixture';d['Name']='HUD UI TEST FIXTURE'
(P/'contract_fixture.rviz').write_text(yaml.safe_dump(rv,sort_keys=False))
rclpy.init();n=rclpy.create_node('hud_contract_fixture_read_only');pub=n.create_publisher(String,'/hud_contract_fixture',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
log=(P/'contract_rviz.log').open('x');process=subprocess.Popen(['rviz2','-d',str(P/'contract_fixture.rviz')],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
 begin=time.monotonic();w=None
 while time.monotonic()-begin<30:
  rclpy.spin_once(n,timeout_sec=.1);w=window(process.pid)
  if w:break
  assert process.poll() is None
 assert w
 data=cost_hud_json(dict(goal=20.,control=2.,risk=6.,slack=4.,total=32.),stamp=123.45,speed=.28,elapsed=.086,accepted=False,horizon=20,dt=.1,plan_id=7,dt_schedule=[.1]*8+[.2]*12,sigma_end=.65,theta_end=5.,status_label='BLACKOUT / COASTING')
 def send_for(data,seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   pub.publish(String(data=data));rclpy.spin_once(n,timeout_sec=.02);time.sleep(.03)
 def fresh_capture(data,path):
  done=threading.Event()
  def publish():
   while not done.wait(.04):pub.publish(String(data=data))
  worker=threading.Thread(target=publish);worker.start()
  try:capture(w,path)
  finally:done.set();worker.join()
 send_for(data,2);fresh_capture(data,P/'rviz_contract_nonuniform_sat.png')
 # Old schema-1 senders need none of the new optional fields.
 legacy=json.loads(data)
 for k in ['horizon_label','sigma_end','theta_end','theta_saturated','status_label']:legacy.pop(k)
 legacy['T']=2.;legacy['solve_ms']=84.
 send_for(json.dumps(legacy),1);fresh_capture(json.dumps(legacy),P/'rviz_contract_legacy.png')
 time.sleep(1.);capture(w,P/'rviz_contract_stale.png')
 assert not n.get_publishers_info_by_topic('/jackal/cmd_vel')
 (P/'contract_receipt.json').write_text(json.dumps(dict(fixture_only=True,not_live_trial_metrics=True,topic='/hud_contract_fixture',nonuniform_payload=json.loads(data),legacy_payload=legacy,no_cmd_vel_publishers=True),indent=2)+'\n')
 print('NATIVE UI CONTRACT SCREENSHOTS PASSED',flush=True)
finally:
 stop(process);log.close();n.destroy_node();rclpy.try_shutdown()
 for f in locks:f.close()
