"""Serial genuine RViz window recordings; every run and command is retained."""
import os,sys,json,time,signal,subprocess,shutil,re,ctypes,fcntl
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_prefix
P=Path(__file__).resolve().parent; R=P.parents[1]
sys.path.insert(0,str(R/'tools/scene_video'))
from view_session import allocate
def save(p,x):p.write_text(json.dumps(x,indent=2)+'\n')
def stop(c):
 for sig,wait in [(signal.SIGINT,6),(signal.SIGTERM,3),(signal.SIGKILL,2)]:
  try:os.killpg(c.pid,sig)
  except ProcessLookupError:break
  try:c.wait(timeout=wait)
  except subprocess.TimeoutExpired:continue
  # Launch may exit before its descendants; signal its group again.
  try:os.killpg(c.pid,signal.SIGTERM)
  except ProcessLookupError:pass
  break
def window(pid):
 for line in subprocess.check_output(['xwininfo','-root','-tree'],text=True).splitlines():
  if 'RViz' not in line and 'rviz' not in line:continue
  m=re.search(r'(0x[0-9a-f]+)',line)
  geometry=re.search(r'(\d+)x(\d+)\+',line)
  if m and geometry and int(geometry[1])>=1200 and int(geometry[2])>=700:
   prop=subprocess.run(['xprop','-id',m[1],'_NET_WM_PID'],capture_output=True,text=True).stdout
   if re.search(r'=\s*'+str(pid)+r'\b',prop):return m[1]
def raise_window(w):
 x=ctypes.CDLL('libX11.so.6');x.XOpenDisplay.restype=ctypes.c_void_p
 d=x.XOpenDisplay(None);assert d
 x.XRaiseWindow.argtypes=[ctypes.c_void_p,ctypes.c_ulong];x.XFlush.argtypes=[ctypes.c_void_p]
 x.XRaiseWindow(d,int(w,16));x.XFlush(d)
def main():
 entries=json.loads((P/'recording_manifest.json').read_text())['entries']
 select=sys.argv[1:] or [str(i) for i in range(len(entries))]
 for ix in map(int,select):
  item=entries[ix];e=item['entry'];fam=item['family'];src=P/('experiment_src_'+fam);cfg=P/'configs'/fam/e['variant']
  dest=P/'runs'/e['trial_id'];dest.mkdir(exist_ok=False)
  domain,port,locks=allocate(P/'session_locks')
  h=json.loads((R/'results/73_horizon_comparison_v2_20261206/schedules.json').read_text())[e['variant']] if fam=='horizon' else [.1]*20
  pkg=src/'sa_srm_mpc_ros' if fam=='horizon' else src/'sa_srm_mpc_ros/sa_srm_mpc_ros'
  env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(dest/'ros'),GAZEBO_LOG_PATH=str(dest/'gazebo'),CASTOR_EXP_RTF='1.0',SA_EXP78_ROOT=str(P),CASTOR_EXP_GAZEBO_PLUGIN_PATH=str(Path(get_package_prefix('sa_srm_mpc_gazebo'))/'lib'),AMENT_PREFIX_PATH=str(P/('launch_'+fam))+os.pathsep+os.environ.get('AMENT_PREFIX_PATH',''),PYTHONPATH=os.pathsep.join(([str(src/'sa_srm_mpc_ros')] if fam=='blackout' else [])+[str(src),str(R),os.environ.get('PYTHONPATH','')]))
  if fam=='blackout':env['SA_EXP77_TRIGGER']='1'
  code='import mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node; print(*[m.__file__ for m in (mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node)],sep="\\n")'
  paths=subprocess.check_output([sys.executable,'-B','-c',code],cwd=cfg,env=env,text=True)
  assert all(str(src) in str(Path(s).resolve()) for s in paths.splitlines()),paths
  (dest/'import_resolution.txt').write_text(paths)
  save(dest/'trial_spec.json',e)
  save(dest/'trial.json',dict(e,config_name=e['variant'],scene='scene1',mode='motion',robot_radius_m=.3,speed_limit_mps=.28,dt=.1,horizon=20,horizon_s=sum(h),rtf=1.,plan_steps=3,executable_prefix_s=.3,lease_s=.1,solve_budget_s=.15,escape_budget_s=.085,max_observation_age_s=.3,max_wall_seconds=90,seconds_limit_wall=90,post_goal_seconds=0,control_scheduler='Frozen v2.0-paper-base controller'))
  for name in ['config.yaml','integration_config.yaml','prediction_config.yaml','lidar_config.yaml']:shutil.copyfile(cfg/name,dest/(name if name=='lidar_config.yaml' else 'mpc_'+name))
  shutil.copyfile(R/'sa_srm_mpc_gazebo/maps/scene1.txt',dest/'map.txt')
  rv=yaml.safe_load((R/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz').read_text());rv['Panels']=[]
  rv['Visualization Manager']['Displays']=[d for d in rv['Visualization Manager']['Displays'] if d['Class']!='sa_srm_mpc_rviz/CostHUD']
  rv['Visualization Manager']['Views']['Current'].update(Distance=10.,Pitch=1.54,Yaw=-1.5707963268,**{'Focal Point':dict(X=0.,Y=1.5,Z=0.)})
  rv['Window Geometry']=dict(Width=1920,Height=1050,X=20,Y=40)
  (dest/'presentation.rviz').write_text(yaml.safe_dump(rv,sort_keys=False))
  imp=e['scan_impairment'];args=dict(stage1_root=cfg,world=P/'scene1_rtf10.world',lidar_config=cfg/'lidar_config.yaml',scenario='crossing',trial_spec=dest/'trial_spec.json',gazebo_seed=e['gazebo_seed'],spawn_x=e['spawn'][0],spawn_y=e['spawn'][1],spawn_yaw=e['yaw'],goal_x=e['goal'][0],goal_y=e['goal'][1],scan_noise_std=imp['noise_std_m'],scan_delay=imp['delay_sim_s'],scan_seed=imp['seed'],solve_budget=.15,speed_limit=.28,dry_run='false',shadow_mode='false',gui='false',trace_path=dest/'controller.jsonl')
  commands=dict(clock=[sys.executable,'-B',str(P/'clock_observer.py'),str(dest/'clock.jsonl')],recorder=[sys.executable,'-B',str(src/'scene_tools/moving_lidar_record.py'),'--output',str(dest/'recording.jsonl'),'--names','r3_a','--seconds','160'],visualization=['ros2','launch','sa_srm_mpc_gazebo','lidar_visualization.launch.py','rviz:=false','odom_topic:=/ground_truth/odom',f'prediction_steps:={round(sum(h)*10)}','obstacle_height:=0.7'],rviz=['rviz2','-d',str(dest/'presentation.rviz'),'--ros-args','-p','use_sim_time:=true'],simulation=['ros2','launch','sa_srm_mpc_gazebo','wall_dynamic.launch.py',*(f'{k}:={v}' for k,v in args.items())])
  children=[];files=[];outcome='timed_out';begin=time.monotonic()
  def launch(name):
   f=(dest/(name+'.log')).open('x');files.append(f)
   c=subprocess.Popen(commands[name],cwd=cfg,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append(c);return c
  try:
   print('START',ix,e['trial_id'],flush=True)
   for name in ['clock','recorder','visualization']:launch(name)
   rvproc=launch('rviz');w=None
   for _ in range(150):
    if rvproc.poll() is not None:raise RuntimeError('RViz exited')
    w=window(rvproc.pid)
    if w:break
    time.sleep(.2)
   assert w,'No owned RViz window'
   raise_window(w);time.sleep(2)
   save(dest/'capture_clock.json',dict(wall=time.time(),steady=time.monotonic(),window_id=w,rviz_pid=rvproc.pid))
   commands['capture']=[sys.executable,'-B',str(P/'capture_window.py'),w,str(dest)]
   cap=launch('capture');time.sleep(1)
   assert cap.poll() is None,'Capture exited'
   save(dest/'commands.json',dict(commands=commands,ros_domain=domain,gazebo_port=port,requested_rtf=1.0,env={k:env[k] for k in ['PYTHONPATH','AMENT_PREFIX_PATH','CASTOR_EXP_RTF','SA_EXP78_ROOT']},family=fam,schedule=h))
   sim=launch('simulation');begin=time.monotonic();goalwall=None
   while time.monotonic()-begin<90:
    if any(c.poll() is not None for c in children):outcome='process_exited';break
    tr=dest/'controller.jsonl'
    if tr.exists() and b'"event": "goal_reached"' in tr.read_bytes():
     if goalwall is None:goalwall=time.monotonic();outcome='goal_reached'
     if time.monotonic()-goalwall>1.0:break
    time.sleep(.2)
   save(dest/'outcome.json',dict(outcome=outcome,wall_seconds=time.monotonic()-begin,recorded_with_gui=True))
  finally:
   for c in reversed(children):stop(c)
   for f in files:f.close()
   for lock in locks:lock.close()
  for name,script in [('evaluation',src/'scene_tools/evaluate_wall_dynamic.py'),('posthoc',P/'posthoc_metrics.py')]:
   with (dest/(name+'.log')).open('x') as f:code=subprocess.run([sys.executable,'-B',str(script),str(dest)],cwd=cfg,env=env,stdout=f,stderr=subprocess.STDOUT).returncode
   assert code==0,(name,code)
  print('DONE',e['trial_id'],outcome,flush=True)
if __name__=='__main__':main()
