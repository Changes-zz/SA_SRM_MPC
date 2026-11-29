from pathlib import Path
import subprocess,sys,os
root=Path('/home/changes/Research/SA_SRM_MPC');sys.path.insert(0,str(root/'tools/scene_video'))
from view_session import allocate
domain,port,locks=allocate(root/'runtime_ros/log/view_sessions')
p=root/'results/56_escape_reserve_refinement_20261129/pilot/dual_01'
try:
 subprocess.run([sys.executable,str(root/'sa_srm_mpc_ros/tools/run_wall_smoke.py'),'--output',str(p),'--scene','scene1','--scenario','dual','--mode','motion','--seconds','90','--post-goal-seconds','0','--domain',str(domain),'--port',str(port),'--scan-noise-std','.01','--scan-delay','.05','--scan-seed','4501'],check=True,env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
 subprocess.run([sys.executable,str(root/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),str(p)],check=True)
finally:
 for lock in locks:lock.close()
