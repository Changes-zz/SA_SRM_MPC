"""Serial Gazebo runs with immutable manifest, per-run allocation and durable receipts."""
import os,sys,json,time,signal,subprocess,fcntl,hashlib,shutil
from contextlib import ExitStack
from pathlib import Path
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1];SRC=OUT/'experiment_src'
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
from ament_index_python.packages import get_package_prefix
MARKER=f'SA_EXP75_ROOT={OUT}'
def save(path,obj):
 p=path.with_suffix(path.suffix+'.tmp');p.write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n');p.replace(path)
def load(path):return json.loads(path.read_text())
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def owned():
 result=[]
 for p in Path('/proc').iterdir():
  if not p.name.isdecimal() or int(p.name)==os.getpid():continue
  try:
   if MARKER.encode() in (p/'environ').read_bytes().split(b'\0'):
    cmd=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
    if cmd:result.append({'pid':int(p.name),'command':cmd})
  except OSError:pass
 return result
def stop(child):
 for sig,limit in ((signal.SIGINT,8),(signal.SIGTERM,3),(signal.SIGKILL,2)):
  try:os.killpg(child.pid,sig)
  except ProcessLookupError:break
  end=time.monotonic()+limit
  while time.monotonic()<end:
   child.poll()
   try:os.killpg(child.pid,0)
   except ProcessLookupError:child.wait();return
   time.sleep(.05)
 child.wait(timeout=2)
def main():
 gate=load(OUT/'preflight_passed.json');assert gate['passed'] and all(sha(OUT/p)==h for p,h in gate['hashes'].items())
 entries=load(OUT/'trials_manifest.json')['entries'];assert len(entries)==28
 smoke='--smoke' in sys.argv
 if smoke:entries=[next(e for e in entries if e['scenario']=='crossing' and e['group']=='nominal' and e['seed_id']==0 and e['variant']==v) for v in load(OUT/'trials_manifest.json')['variants']]
 assert not owned()
 receipt=OUT/('smoke_receipts.jsonl' if smoke else 'trial_execution.jsonl')
 completed=set()
 if receipt.exists():
  if '--resume' not in sys.argv: raise RuntimeError('Receipt already exists; use --resume')
  previous=[json.loads(x) for x in receipt.read_text().splitlines()]
  completed={r['trial_id'] for r in previous}
  if len(completed)!=len(previous) or not completed.issubset({e['trial_id'] for e in entries}):raise RuntimeError('Invalid or duplicate receipts')
  if any(not (OUT/('smoke_trials' if smoke else 'trials')/e['trial_id']).is_dir() for e in entries if e['trial_id'] in completed):raise RuntimeError('Receipt has missing trial directory')
  entries=[e for e in entries if e['trial_id'] not in completed]

 env=os.environ.copy()
 for d in ('tmp','ros_home','cache','mpl','session_locks'):(OUT/d).mkdir(exist_ok=True)
 env.update(PYTHONPATH=os.pathsep.join((str(SRC),str(ROOT),env.get('PYTHONPATH',''))), PYTHONDONTWRITEBYTECODE='1', OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',NUMEXPR_NUM_THREADS='1', TMPDIR=str(OUT/'tmp'),ROS_HOME=str(OUT/'ros_home'),MPLCONFIGDIR=str(OUT/'mpl'),XDG_CACHE_HOME=str(OUT/'cache'),CASTOR_EXP_GAZEBO_PLUGIN_PATH=str(Path(get_package_prefix('sa_srm_mpc_gazebo'))/'lib'),AMENT_PREFIX_PATH=str(OUT/'launch_overlay')+os.pathsep+env.get('AMENT_PREFIX_PATH',''))
 for v in load(OUT/'trials_manifest.json')['variants']:
  config=OUT/'configs'/v
  code="from pathlib import Path; import mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node; print(*[str(Path(m.__file__).resolve()) for m in (mpc.robot_dynamics,integration.evaluation,sa_srm_mpc_ros.node)],sep='\\n')"
  paths=subprocess.check_output([sys.executable,'-c',code],cwd=config,env=env,text=True).splitlines()
  assert paths==[str(SRC/p) for p in ('mpc/robot_dynamics.py','integration/evaluation.py','sa_srm_mpc_ros/node.py')],paths
 if not smoke:
  smoke_results=load(OUT/'smoke_verification.json');assert smoke_results['passed'],smoke_results
 with (OUT/'serial_execution.lock').open('a') as lock:
  fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
  for entry in entries:
   dest=OUT/('smoke_trials' if smoke else 'trials')/entry['trial_id'];config=OUT/'configs'/entry['variant'];dest.mkdir(parents=True,exist_ok=False)
   domain,port,locks=allocate(OUT/'session_locks')
   try:
    save(dest/'trial_spec.json',entry)
    for name in ('config.yaml','integration_config.yaml','prediction_config.yaml','lidar_config.yaml'):shutil.copyfile(config/name,dest/(name if name=='lidar_config.yaml' else 'mpc_'+name))
    shutil.copyfile(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dest/'map.txt')
    h=load(OUT/'schedules.json')[entry['variant']]
    save(dest/'trial.json',dict(entry,config_name=entry['variant'],scene='scene1',mode='motion',robot_radius_m=.3,speed_limit_mps=.28,dt=.1,horizon=20,horizon_s=sum(h),rtf=1.,plan_steps=3,executable_prefix_s=.3,lease_s=.1,solve_budget_s=.15,escape_budget_s=.085,max_observation_age_s=.3,max_wall_seconds=90,seconds_limit_wall=90,post_goal_seconds=0,control_scheduler='Frozen v2.0-paper-base controller'))
    names={'crossing':['r3_a'],'dual':['r3_a','r3_b'],'mixed':['r3_a','r3_static']}[entry['scenario']];imp=entry['scan_impairment']
    recorder=[sys.executable,str(SRC/'scene_tools/moving_lidar_record.py'),'--output',str(dest/'recording.jsonl'),'--names',*names,'--seconds','160']
    args=dict(stage1_root=config,world=OUT/'scene1_rtf10.world',lidar_config=config/'lidar_config.yaml',scenario=entry['scenario'],trial_spec=dest/'trial_spec.json',gazebo_seed=entry['gazebo_seed'],spawn_x=entry['spawn'][0],spawn_y=entry['spawn'][1],spawn_yaw=entry['yaw'],goal_x=entry['goal'][0],goal_y=entry['goal'][1],scan_noise_std=imp['noise_std_m'],scan_delay=imp['delay_sim_s'],scan_seed=imp['seed'],solve_budget=.15,speed_limit=.28,dry_run='false',shadow_mode='false',gui='false',trace_path=dest/'controller.jsonl')
    commands={'recorder':recorder,'simulation':['ros2','launch','sa_srm_mpc_gazebo','wall_dynamic.launch.py',*(f'{k}:={v}' for k,v in args.items())]}
    save(dest/'commands.json',dict(commands=commands,ros_domain=domain,gazebo_port=port,manifest_sha256=sha(OUT/'trials_manifest.json')))
    tenv=dict(env,ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',GAZEBO_MODEL_DATABASE_URI='',ROS_LOG_DIR=str(dest/'ros'),GAZEBO_LOG_PATH=str(dest/'gazebo'),CASTOR_EXP_RTF='1.0',SA_EXP75_ROOT=str(OUT))
    print('START',entry['trial_id'],flush=True);start=time.monotonic();outcome='timed_out';offset=0;tail=b''
    with ExitStack() as stack:
     children=[]
     for name,command in commands.items():
      f=stack.enter_context((dest/(name+'.log')).open('x'));child=subprocess.Popen(command,cwd=config,env=tenv,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);stack.callback(stop,child);children.append(child)
     while time.monotonic()-start<90:
      if any(c.poll() is not None for c in children):outcome='process_exited';break
      trace=dest/'controller.jsonl'
      if trace.exists():
       with trace.open('rb') as f:f.seek(offset);chunk=tail+f.read();offset=f.tell()
       if b'"event": "goal_reached"' in chunk:outcome='goal_reached';break
       tail=chunk[-100:]
      time.sleep(.25)
    save(dest/'outcome.json',dict(outcome=outcome,wall_seconds=time.monotonic()-start))
    codes={}
    for name,script in [('evaluation',SRC/'scene_tools/evaluate_wall_dynamic.py'),('posthoc',OUT/'posthoc_metrics.py')]:
     with (dest/(name+'.log')).open('x') as f:codes[name+'_exit']=subprocess.run([sys.executable,str(script),str(dest)],cwd=config,env=tenv,stdout=f,stderr=subprocess.STDOUT).returncode
     save(dest/(name+'_exit.json'),codes[name+'_exit'])
    r={k:entry[k] for k in ('trial_id','scenario','group','seed_id','variant')}|load(dest/'outcome.json')|codes
    with receipt.open('a') as f:f.write(json.dumps(r,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
    print('DONE',r,flush=True)
    assert not owned(),owned()
   finally:
    for l in locks:l.close()
  save(OUT/('smoke_cleanup.json' if smoke else 'cleanup.json'),dict(clean=not owned(),remaining_owned_children=owned()))
if __name__=='__main__':main()
