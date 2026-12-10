"""Twelve serial, headless trials after hard mathematical gates; no selected retries."""
from contextlib import ExitStack
from pathlib import Path
import argparse,hashlib,json,os,shutil,signal,subprocess,sys,time
import numpy as np
from prepare import OUT,ROOT,SRC,REF,PROFILES,save,sha,protected
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
from ament_index_python.packages import get_package_prefix

def stop(p):
 for sig,wait in ((signal.SIGINT,8),(signal.SIGTERM,3),(signal.SIGKILL,2)):
  try:os.killpg(p.pid,sig)
  except ProcessLookupError:return
  try:p.wait(timeout=wait)
  except subprocess.TimeoutExpired:continue
  try:os.killpg(p.pid,0)
  except ProcessLookupError:return

def source_hashes():
 return {str(p.relative_to(SRC)):sha(p) for p in SRC.rglob('*.py') if '__pycache__' not in p.parts}

def run(profile,scene,domain,port,output):
 dest=output/'nominal'/profile/f'{scene}_01'
 if dest.exists():raise FileExistsError(f'Refusing to overwrite any prior trial: {dest}')
 dest.mkdir(parents=True)
 cfg=OUT/'configs'/profile;h=PROFILES[profile]
 for name in ('config.yaml','integration_config.yaml','prediction_config.yaml'):shutil.copyfile(cfg/name,dest/('mpc_'+name))
 shutil.copyfile(cfg/'lidar_config.yaml',dest/'lidar_config.yaml');shutil.copyfile(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dest/'map.txt')
 tr=dict(profile=profile,scene='scene1',scenario=scene,mode='motion',spawn=[0.,-1.],goal=[0.,4.],
  robot_radius_m=.3,speed_limit_mps=.28,dt=.1,dt_schedule=h,horizon=20,horizon_s=round(sum(h),9),rtf=1.,plan_steps=3,
  executable_prefix_s=.3,lease_s=.1,solve_budget_s=.15,escape_budget_s=.085,max_observation_age_s=.3,
  cv_base_step_s=.1,scan_impairment=dict(noise_std_m=0.,delay_sim_s=0.,seed=1),max_wall_seconds=140,
  control_scheduler='58 supervisor; original 85ms prediction solve cap and 100ms lease unchanged')
 save(dest/'trial.json',tr);save(dest/'source_sha256.json',source_hashes())
 env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',
  GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(dest/'ros'),
  GAZEBO_LOG_PATH=str(dest/'gazebo'),OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',
  CASTOR_EXP_GAZEBO_PLUGIN_PATH=str(Path(get_package_prefix('sa_srm_mpc_gazebo'))/'lib'),CASTOR_EXP_RTF='1.0')
 env['PYTHONPATH']=str(SRC)+':'+str(ROOT)+':'+env.get('PYTHONPATH','')
 env['AMENT_PREFIX_PATH']=str(OUT/'launch_overlay')+':'+env.get('AMENT_PREFIX_PATH','')
 check="from pathlib import Path;import mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node;print('\\n'.join(str(Path(m.__file__).resolve()) for m in (mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node)))"
 actual=subprocess.check_output([sys.executable,'-c',check],cwd=cfg,env=env,text=True).splitlines()
 expected=[str(SRC/'mpc/robot_dynamics.py'),str(SRC/'integration/evaluation.py'),str(SRC/'sa_srm_mpc_ros/node.py')]
 assert actual==expected,(actual,expected)
 names=['r3_a']+(['r3_b'] if scene=='dual' else [])+(['r3_static'] if scene=='mixed' else [])
 tools=ROOT/'sa_srm_mpc_ros/tools'
 commands=[('recorder',[sys.executable,str(tools/'moving_lidar_record.py'),'--output',str(dest/'recording.jsonl'),'--names',*names,'--seconds','160']),
  ('simulation',['ros2','launch','sa_srm_mpc_gazebo','wall_dynamic.launch.py',f'stage1_root:={cfg}',f'world:={OUT/"scene1_rtf10.world"}',
  f'lidar_config:={cfg/"lidar_config.yaml"}',f'scenario:={scene}','solve_budget:=0.15','speed_limit:=0.28','dry_run:=false','shadow_mode:=false','gui:=false',f'trace_path:={dest/"controller.jsonl"}'])]
 print('START',profile,scene,flush=True);outcome='timed_out';started=time.monotonic();goal=None
 with ExitStack() as stack:
  children=[]
  for name,cmd in commands:
   log=stack.enter_context((dest/f'{name}.log').open('w'))
   p=subprocess.Popen(cmd,cwd=cfg,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append(p);stack.callback(stop,p)
  while time.monotonic()-started<140:
   if any(p.poll() is not None for p in children):outcome='process_exited';break
   trace=dest/'controller.jsonl'
   if trace.exists() and '"event": "goal_reached"' in trace.read_text():
    if goal is None:goal=time.monotonic();outcome='goal_reached'
    if time.monotonic()-goal>(8 if scene=='occlusion' else 2):break
   time.sleep(.25)
 save(dest/'outcome.json',dict(outcome=outcome,wall_seconds=time.monotonic()-started))
 with (dest/'evaluation.log').open('w') as log:
  evaluation=subprocess.run([sys.executable,str(tools/'evaluate_wall_dynamic.py'),str(dest)],env=env,stdout=log,stderr=subprocess.STDOUT)
 print('DONE',profile,scene,outcome,'eval',evaluation.returncode,flush=True)
 assert source_hashes()==json.loads((OUT/'frozen_source_sha256.json').read_text()),'Experiment source changed while running'
 return outcome,evaluation.returncode

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=OUT);args=parser.parse_args();output=args.output.resolve()
 assert (OUT/'gates_passed.json').exists(),'Mandatory pre-simulation gates not passed'
 assert protected()==json.loads((OUT/'protected_sha256.json').read_text()),'Main source changed'
 frozen=source_hashes();p=OUT/'frozen_source_sha256.json'
 if p.exists():assert frozen==json.loads(p.read_text())
 else:save(p,frozen)
 domain,port,locks=allocate(OUT/'session_locks')
 try:
  for profile in PROFILES:
   for scene in ('dual','mixed','crossing','occlusion'):run(profile,scene,domain,port,output)
 finally:
  for lock in locks:lock.close()
if __name__=='__main__':main()
