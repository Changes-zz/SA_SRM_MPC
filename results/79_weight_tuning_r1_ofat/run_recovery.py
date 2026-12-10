from pathlib import Path
import sys, os, subprocess, json, time
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
entries=json.loads((OUT/'preflight.json').read_text())
(OUT/'trials').mkdir(exist_ok=True)
(OUT/'session_locks').mkdir(exist_ok=True)
env=dict(os.environ, PYTHONPATH=str(ROOT/'sa_srm_mpc_ros/tools')+os.pathsep+os.environ.get('PYTHONPATH',''), PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',ROS_LOCALHOST_ONLY='1',GAZEBO_MODEL_DATABASE_URI='')
recovery={'base_nominal','base_impaired','goal_0p1','goal_0p3','goal_3p0','goal_10p0','ctrl_10x','ctrl_50x','ctrl_200x','slack_200'}
for e in entries:
 name=e['variant']
 if name not in recovery: continue
 trial=OUT/'trials'/(name+'_launch_recovery')
 if trial.exists():
  print('RETAIN EXISTING',name,flush=True); continue
 domain,port,locks=allocate(OUT/'session_locks')
 try:
  imp=name!='base_nominal'; speed=e['parameters']['speed']
  cmd=[sys.executable,str(ROOT/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),'--output',str(trial),'--mpc-root',str(OUT/'mpc_roots'/name),'--scene','scene1','--scenario','crossing','--mode','motion','--seconds','90','--scan-noise-std','0.01' if imp else '0','--scan-delay','0.05' if imp else '0','--scan-seed','4401' if imp else '1','--speed-limit',str(speed),'--domain',str(domain),'--port',str(port)]
  print('START',name,flush=True);start=time.monotonic()
  with (OUT/f'{name}_launch_recovery_runner.log').open('x') as log: code=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
  results={'variant':name,'attempt':'launch_recovery','runner_exit':code,'wall_s':time.monotonic()-start,'command':cmd}
  for label,script in [('evaluate',ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),('posthoc',ROOT/'results/73_horizon_comparison_v2_20261206/posthoc_metrics.py')]:
   if trial.exists():
    with (trial/f'{label}.log').open('w') as log: results[label+'_exit']=subprocess.run([sys.executable,str(script),str(trial)],env=env,stdout=log,stderr=subprocess.STDOUT).returncode
  with (OUT/'recovery_execution.jsonl').open('a') as f:f.write(json.dumps(results)+'\n');f.flush();os.fsync(f.fileno())
  print('DONE',name,results,flush=True)
  if code: raise RuntimeError('Launch failed; stopping before next trial')
 finally:
  for lock in locks:lock.close()
