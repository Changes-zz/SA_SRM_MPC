from pathlib import Path
import json, os, subprocess, sys, time
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
entries=json.loads((OUT/'preflight.json').read_text())
if len(sys.argv)>1:
 entries=[e for e in entries if e['variant']==sys.argv[1]]
assert entries
(OUT/'trials').mkdir(exist_ok=True)
env=dict(os.environ,PYTHONPATH=str(ROOT/'sa_srm_mpc_ros/tools')+os.pathsep+os.environ.get('PYTHONPATH',''),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',ROS_LOCALHOST_ONLY='1',GAZEBO_MODEL_DATABASE_URI='')
for e in entries:
 for condition,noise,delay,seed in [('nominal','0','0','1'),('imp4401','0.01','0.05','4401'),('imp4402','0.01','0.05','4402')]:
  base=e['variant']+'_'+condition
  for attempt in range(10):
   name=base+('' if attempt == 0 else '_launch_recovery' if attempt == 1 else '_launch_recovery_'+str(attempt)); trial=OUT/'trials'/name
   if trial.exists():
    existing=[json.loads(x) for x in (OUT/'execution.jsonl').read_text().splitlines() if json.loads(x)['attempt']==name]
    if not existing: raise RuntimeError('Unrecorded existing attempt: '+name)
    if existing[0]['runner_exit']==0: break
    if existing[0]['controller_request_seen']: raise RuntimeError('Cannot retry an encounter: '+name)
    continue
   domain,port,locks=allocate(OUT/'session_locks')
   try:
    cmd=[sys.executable,str(ROOT/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),'--output',str(trial),'--mpc-root',str(OUT/'mpc_roots'/e['variant']),'--scene','scene1','--scenario','crossing','--mode','motion','--seconds','90','--scan-noise-std',noise,'--scan-delay',delay,'--scan-seed',seed,'--speed-limit',str(e['parameters']['speed']),'--domain',str(domain),'--port',str(port)]
    print('START',name,flush=True); start=time.monotonic()
    with (OUT/(name+'_runner.log')).open('x') as log: code=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
    record={'variant':e['variant'],'condition':condition,'attempt':name,'runner_exit':code,'wall_s':time.monotonic()-start,'command':cmd}
    for label,script in [('evaluate',ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),('posthoc',ROOT/'results/73_horizon_comparison_v2_20261206/posthoc_metrics.py')]:
     if trial.exists():
      with (trial/(label+'.log')).open('w') as log: record[label+'_exit']=subprocess.run([sys.executable,str(script),str(trial)],env=env,stdout=log,stderr=subprocess.STDOUT).returncode
    trace=(trial/'controller.jsonl').read_text() if (trial/'controller.jsonl').exists() else ''
    requests='"event": "request"' in trace
    record['controller_request_seen']=requests
    with (OUT/'execution.jsonl').open('a') as f: f.write(json.dumps(record)+'\n'); f.flush(); os.fsync(f.fileno())
    print('DONE',name,'exit',code,'request',requests,flush=True)
   finally:
    for lock in locks:lock.close()
   time.sleep(2)
   if code==0: break
   if requests or attempt >= 2: raise RuntimeError('Encounter or repeated launch failure; inspect before continuing: '+name)
  else: raise RuntimeError('Failed '+base)
