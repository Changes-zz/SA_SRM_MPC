from pathlib import Path
import subprocess,sys,os
root=Path('/home/changes/Research/SA_SRM_MPC');sys.path.insert(0,str(root/'tools/scene_video'))
from view_session import allocate
domain,port,locks=allocate(root/'runtime_ros/log/view_sessions')
try:
 for group,reps,extra in [('impaired',1,['--impaired']),('nominal',3,[])]:
  subprocess.run([sys.executable,str(root/'sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py'),
    '--output',str(root/'results/57_dynamic_slack_condensation_20261129'/group),
    '--repetitions',str(reps),'--domain',str(domain),'--port',str(port),
    '--continue-after-failure',*extra],check=True,
    env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
finally:
 for lock in locks:lock.close()
