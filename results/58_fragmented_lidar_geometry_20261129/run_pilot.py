from pathlib import Path
import subprocess,sys,os
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'tools/scene_video'))
from view_session import allocate
domain,port,locks=allocate(root/'runtime_ros/log/view_sessions')
try:
 for scene,seed in [('mixed',None),('mixed',4601)]:
  p=Path(__file__).resolve().parent/('pilot_nominal' if seed is None else 'pilot_impaired')/f'{scene}_01'
  subprocess.run([sys.executable,str(root/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),'--output',str(p),'--scene','scene1','--scenario',scene,'--mode','motion','--seconds','90','--post-goal-seconds','0','--domain',str(domain),'--port',str(port),*(['--scan-noise-std','.01','--scan-delay','.05','--scan-seed',str(seed)] if seed is not None else [])],check=True,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
  subprocess.run([sys.executable,str(root/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),str(p)],check=True)
finally:
 for lock in locks:lock.close()
