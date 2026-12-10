from pathlib import Path
import json, os, subprocess, sys, time
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'tools/scene_video'))
from view_session import allocate
entries=json.loads((OUT/'preflight.json').read_text())
env=dict(os.environ,PYTHONPATH=str(ROOT/'sa_srm_mpc_ros/tools')+os.pathsep+os.environ.get('PYTHONPATH',''),PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',ROS_LOCALHOST_ONLY='1',GAZEBO_MODEL_DATABASE_URI='')
(OUT/'trials').mkdir(exist_ok=True)
phase=sys.argv[1]
if phase=='A': pairs=[(e, [('crossing',4401),('dual',4501)]) for e in entries]
elif phase=='B':
 selection=json.loads((OUT/'selection.json').read_text())
 if not selection.get('part_a_complete'): raise RuntimeError('Part A is incomplete')
 winners=selection['winners']
 pairs=[(next(e for e in entries if e['variant']==winner), [('dual',4501),('mixed',4601),('occlusion',4701)]) for winner in winners]
else: raise ValueError(phase)
for e,scenes in pairs:
 for scene,seed in scenes:
  for condition,noise,delay,scan_seed in [('nominal','0','0','1'),('impaired','0.01','0.05',str(seed))]:
   if phase=='A' and scene=='dual' and condition=='impaired': continue
   if phase=='B' and scene=='dual' and condition=='nominal': continue
   base=e['variant']+'_'+scene+'_'+condition
   for attempt in range(3):
    name=base+('' if attempt==0 else '_launch_recovery' if attempt==1 else '_launch_recovery_'+str(attempt)); trial=OUT/'trials'/name
    if trial.exists():
     existing=[json.loads(x) for x in (OUT/'execution.jsonl').read_text().splitlines() if json.loads(x)['attempt']==name]
     if not existing: raise RuntimeError('Unrecorded attempt '+name)
     if existing[0]['runner_exit']==0 or existing[0]['controller_request_seen']: break
     continue
    domain,port,locks=allocate(OUT/'session_locks')
    try:
     cmd=[sys.executable,str(ROOT/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),'--output',str(trial),'--mpc-root',str(OUT/'mpc_roots'/e['variant']),'--scene','scene1','--scenario',scene,'--mode','motion','--seconds','90','--post-goal-seconds','8' if scene=='occlusion' else '0','--scan-noise-std',noise,'--scan-delay',delay,'--scan-seed',scan_seed,'--speed-limit','0.28','--domain',str(domain),'--port',str(port)]
     print('START',name,flush=True); start=time.monotonic()
     with (OUT/(name+'_runner.log')).open('x') as log: code=subprocess.run(cmd,env=env,stdout=log,stderr=subprocess.STDOUT).returncode
     record={'variant':e['variant'],'scenario':scene,'condition':condition,'attempt':name,'runner_exit':code,'wall_s':time.monotonic()-start,'command':cmd}
     for label,script in [('evaluate',ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),('posthoc',ROOT/'results/73_horizon_comparison_v2_20261206/posthoc_metrics.py')]:
      if trial.exists():
       with (trial/(label+'.log')).open('w') as log: record[label+'_exit']=subprocess.run([sys.executable,str(script),str(trial)],env=env,stdout=log,stderr=subprocess.STDOUT).returncode
     trace=(trial/'controller.jsonl').read_text() if (trial/'controller.jsonl').exists() else ''
     record['controller_request_seen']='"event": "request"' in trace
     with (OUT/'execution.jsonl').open('a') as f: f.write(json.dumps(record)+'\n'); f.flush(); os.fsync(f.fileno())
     print('DONE',name,'exit',code,'request',record['controller_request_seen'],flush=True)
    finally:
     for lock in locks: lock.close()
    time.sleep(2)
    if code==0 or record['controller_request_seen']: break
   else: print('LAUNCH FAILED',base,flush=True)
