"""Freeze three isolated source trees; preserve the complete current main workspace."""
from pathlib import Path
import hashlib,json,shutil,subprocess
import yaml
OUT=Path(__file__).resolve().parent; ROOT=OUT.parents[1]
SRC=OUT/'experiment_src'; REF=ROOT/'results/63_realtime_n20_horizon_eval_20261202'
PROFILES={'uniform_2.0s':[.1]*20,'nu_8x010_12x020':[.1]*8+[.2]*12,'nu_6x010_14x020':[.1]*6+[.2]*14}
def save(p,x):p.write_text(json.dumps(x,indent=2,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def protected():
 paths=[ROOT/n for n in ('config.yaml','integration_config.yaml','prediction_config.yaml','risk_config.yaml','settings.py','README.md')]
 for d in ('mpc','integration','risk','prediction','environment','sa_srm_mpc_ros','sa_srm_mpc_gazebo','sa_srm_mpc_rviz','tests'):
  paths += [p for p in (ROOT/d).rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.suffix not in ('.pyc','.mp4')]
 return {str(p.relative_to(ROOT)):sha(p) for p in paths}
def setup():
 if (OUT/'protected_sha256.json').exists():
  expected=json.loads((OUT/'protected_sha256.json').read_text());assert protected()==expected,'Main workspace changed';return
 save(OUT/'protected_sha256.json',protected())
 save(OUT/'initial_git_state.json',{'head':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
  'tracked_diff_sha256':hashlib.sha256(subprocess.check_output(['git','diff','--binary'],cwd=ROOT)).hexdigest()})
 SRC.mkdir()
 for name,origin in [('mpc',ROOT/'mpc'),('integration',ROOT/'integration'),('sa_srm_mpc_ros',ROOT/'sa_srm_mpc_ros/sa_srm_mpc_ros')]:
  shutil.copytree(origin,SRC/name,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
 # Keep 58 supervisor/scheduling; carry only result telemetry types/worker from 63.
 p=SRC/'sa_srm_mpc_ros/core.py';s=p.read_text();s=s.replace('    costs: tuple = ()', '''    solver_success: bool = None
    solver_elapsed: float = None
    cost_terms: tuple = ()
    sigma_end: tuple = ()
    clearance_end: tuple = ()
    theta_end: tuple = ()
    homotopy: dict = None
    costs: tuple = ()''');p.write_text(s)
 shutil.copyfile(REF/'experiment_src/sa_srm_mpc_ros/worker.py',SRC/'sa_srm_mpc_ros/worker.py')
 # Rich result tracing only; not the 62/63 experimental scheduling policy.
 old=(REF/'experiment_src/sa_srm_mpc_ros/node.py').read_text()
 trace=old[old.index('    def _emit_result_trace'):old.index('    @timed_callback\n    def on_result')]
 p=SRC/'sa_srm_mpc_ros/node.py';s=p.read_text();a=s.index('    def _emit_result_trace');b=s.index('    @timed_callback\n    def on_result',a)
 s=s[:a]+trace+s[b:];s=s.replace("        self.get_logger().info('Stage 1 root:","        self.get_logger().info(f'Experiment controller source: {Path(__file__).resolve()}')\n        self.get_logger().info('Stage 1 root:")
 p.write_text(s)
 shutil.copyfile(REF/'experiment_src/sa_srm_mpc_ros/srm_shadow.py',SRC/'sa_srm_mpc_ros/srm_shadow.py')
 shutil.copytree(REF/'launch_overlay',OUT/'launch_overlay',symlinks=True)
 shutil.copyfile(REF/'scene1_rtf10.world',OUT/'scene1_rtf10.world')
 for name,steps in PROFILES.items():
  d=OUT/'configs'/name;d.mkdir(parents=True)
  for cfgname in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
   cfg=yaml.safe_load((ROOT/cfgname).read_text());cfg['model'].update(dt=.1,horizon=20,dt_schedule=steps)
   (d/cfgname).write_text(yaml.safe_dump(cfg,sort_keys=False))
  lidar=yaml.safe_load((ROOT/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml').read_text());lidar['bridge'].update(horizon=20,sample_period=.1)
  (d/'lidar_config.yaml').write_text(yaml.safe_dump(lidar,sort_keys=False))
  for name0 in ('mpc','integration'):(d/name0).symlink_to(SRC/name0)
  for name0 in ('prediction','risk','environment','settings.py','sa_srm_mpc_ros','sa_srm_mpc_gazebo'):(d/name0).symlink_to(ROOT/name0)
 save(OUT/'source_before_sha256.json',{str(p.relative_to(SRC)):sha(p) for p in SRC.rglob('*.py')})
if __name__=='__main__':setup()
