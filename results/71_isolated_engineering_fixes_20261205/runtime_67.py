"""Forty frozen nominal paired-seed trials; retain every outcome without selected retries."""
from contextlib import ExitStack
from pathlib import Path
import argparse,json,os,shutil,signal,subprocess,sys,time
from prepare_71 import P as OUT,ROOT,B,save,sha,protected_check
SRC=OUT/'experiment_src';CONFIG=OUT/'configs/71_fixed'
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

def verify():
 from offline_fix_audit import verify_integrity
 verify_integrity()
 frozen=json.loads((OUT/'frozen_source_sha256.json').read_text())['files']
 for name,expected in frozen.items():
  p=OUT/name
  actual='link:'+str(p.readlink()) if p.is_symlink() else sha(p)
  assert actual==expected,name


def run(cell,domain,port,output):
 dest=output/'trials'/cell['trial_id'];scene=cell['scenario']
 if dest.exists():raise FileExistsError(f'Refusing to overwrite prior trial {dest}')
 dest.mkdir(parents=True);save(dest/'trial_spec.json',cell)
 for name in ('config.yaml','integration_config.yaml','prediction_config.yaml'):shutil.copyfile(CONFIG/name,dest/('mpc_'+name))
 shutil.copyfile(CONFIG/'lidar_config.yaml',dest/'lidar_config.yaml');shutil.copyfile(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dest/'map.txt')
 tr=dict(**cell,config_name='71_fixed',scene='scene1',mode='motion',robot_radius_m=.3,speed_limit_mps=.28,
  dt=.1,horizon=20,horizon_s=2.,rtf=1.,plan_steps=3,executable_prefix_s=.3,lease_s=.1,solve_budget_s=.15,
  escape_budget_s=.085,max_observation_age_s=.3,max_wall_seconds=90,seconds_limit_wall=90,
  post_goal_seconds=8 if scene=='occlusion' else 0,control_scheduler='Original58 scalar grid, supervisor,85ms solve cap,100ms lease; diagnostics extension only')
 save(dest/'trial.json',tr);shutil.copyfile(OUT/'frozen_source_sha256.json',dest/'source_sha256.json')
 env=dict(os.environ,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',
  GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(dest/'ros'),GAZEBO_LOG_PATH=str(dest/'gazebo'),
  OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',MPLCONFIGDIR=str(OUT/'mpl'),
  CASTOR_EXP_GAZEBO_PLUGIN_PATH=str(Path(get_package_prefix('sa_srm_mpc_gazebo'))/'lib'),CASTOR_EXP_RTF='1.0')
 env['PYTHONPATH']=str(SRC)+':'+str(ROOT)+':'+env.get('PYTHONPATH','')
 env['AMENT_PREFIX_PATH']=str(OUT/'launch_overlay')+':'+env.get('AMENT_PREFIX_PATH','')
 code="from pathlib import Path;import mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node;print('\\n'.join(str(Path(m.__file__).resolve()) for m in (mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node)))"
 actual=subprocess.check_output([sys.executable,'-c',code],cwd=CONFIG,env=env,text=True).splitlines()
 assert actual==[str(SRC/p) for p in ('mpc/robot_dynamics.py','integration/evaluation.py','sa_srm_mpc_ros/node.py')],actual
 names=['r3_a']+(['r3_b'] if scene=='dual' else [])+(['r3_static'] if scene=='mixed' else [])
 toolroot=SRC/'scene_tools';imp=cell['scan_impairment']
 commands=[('recorder',[sys.executable,str(toolroot/'moving_lidar_record.py'),'--output',str(dest/'recording.jsonl'),'--names',*names,'--seconds','160']),
  ('simulation',['ros2','launch','sa_srm_mpc_gazebo','wall_dynamic.launch.py',f'stage1_root:={CONFIG}',f'world:={OUT/"scene1_rtf10.world"}',
   f'lidar_config:={CONFIG/"lidar_config.yaml"}',f'scenario:={scene}',f'trial_spec:={dest/"trial_spec.json"}',f'gazebo_seed:={cell["gazebo_seed"]}',
   f'spawn_x:={cell["spawn"][0]}',f'spawn_y:={cell["spawn"][1]}',f'spawn_yaw:={cell["yaw"]}',f'goal_x:={cell["goal"][0]}',f'goal_y:={cell["goal"][1]}',
   f'scan_noise_std:={imp["noise_std_m"]}',f'scan_delay:={imp["delay_sim_s"]}',f'scan_seed:={imp["seed"]}',
   'solve_budget:=0.15','speed_limit:=0.28','dry_run:=false','shadow_mode:=false','gui:=false',f'trace_path:={dest/"controller.jsonl"}'])]
 save(dest/'commands.json',dict(commands=commands,ros_domain=domain,gazebo_port=port,manifest_sha256=sha(OUT/'validation_manifest.json')))
 print('START',cell['trial_id'],flush=True);started=time.monotonic();goal=None;offset=0;tail='';outcome='timed_out'
 try:
  with ExitStack() as stack:
   children=[]
   for name,cmd in commands:
    log=stack.enter_context((dest/f'{name}.log').open('w'))
    p=subprocess.Popen(cmd,cwd=CONFIG,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True);children.append(p);stack.callback(stop,p)
   while time.monotonic()-started<90:
    if any(p.poll() is not None for p in children):outcome='process_exited';break
    trace=dest/'controller.jsonl'
    if trace.exists():
     with trace.open() as f:f.seek(offset);chunk=f.read();offset=f.tell()
     text=tail+chunk
     if '"event": "goal_reached"' in text:
      if goal is None:goal=time.monotonic();outcome='goal_reached'
     tail=text[-100:]
    if goal is not None and time.monotonic()-goal>=tr['post_goal_seconds']:break
    time.sleep(.25)
 except BaseException as exc:
  save(dest/'interrupted.json',dict(type=type(exc).__name__,message=str(exc),wall_seconds=time.monotonic()-started));raise
 save(dest/'outcome.json',dict(outcome=outcome,wall_seconds=time.monotonic()-started))
 codes={}
 for name,cmd in [('evaluation',[sys.executable,str(toolroot/'evaluate_wall_dynamic.py'),str(dest)]),('posthoc',[sys.executable,str(OUT/'posthoc_metrics.py'),str(dest)])]:
  with (dest/f'{name}.log').open('w') as log:codes[name]=subprocess.run(cmd,cwd=CONFIG,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
 print('DONE',cell['trial_id'],outcome,codes,flush=True);verify()
 return dict(trial_id=cell['trial_id'],scenario=scene,group=cell['group'],seed_id=cell['seed_id'],outcome=outcome,**{k+'_exit':v for k,v in codes.items()})

def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=OUT);p.add_argument('--resume',action='store_true');args=p.parse_args();output=args.output.resolve();output.mkdir(parents=True,exist_ok=True)
 assert (OUT/'gates_passed.json').exists(),'Pre-simulation tests required'
 report=ROOT/'results/66_uncertainty_calibration_20261204/completion.json'
 assert report.exists(),'Complete offline calibration before launching Gazebo'
 verify();matrix=[e for e in json.loads((OUT/'trials_manifest.json').read_text())['entries'] if e['group']=='nominal'];assert len(matrix)==40
 receipt=output/'trial_execution.jsonl'
 completed=[json.loads(x) for x in receipt.read_text().splitlines()] if args.resume and receipt.exists() else []
 if receipt.exists() and not args.resume:raise FileExistsError('Use explicit --resume to retain completed trials')
 keys=[x['trial_id'] for x in completed];assert len(keys)==len(set(keys));assert set(keys)<=set(e['trial_id'] for e in matrix)
 domain,port,locks=allocate(OUT/'session_locks')
 try:
  for cell in matrix:
   if cell['trial_id'] in keys:
    prior=completed[keys.index(cell['trial_id'])];d=output/'trials'/cell['trial_id'];assert (d/'outcome.json').exists()
    assert json.loads((d/'trial_spec.json').read_text())==cell
    for name in ('evaluation','posthoc'):
     if prior[name+'_exit']==0:assert (d/('summary.json' if name=='evaluation' else 'posthoc_metrics.json')).exists()
    print('RETAIN COMPLETED',cell['trial_id'],flush=True);continue
   result=run(cell,domain,port,output)
   with receipt.open('a') as f:f.write(json.dumps(result)+'\n');f.flush();os.fsync(f.fileno())
 finally:
  for lock in locks:lock.close()
if __name__=='__main__':main()
