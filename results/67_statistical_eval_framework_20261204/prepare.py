"""Frozen baseline paths and immutable-source receipts; no mainline changes."""
from pathlib import Path
import hashlib,json,subprocess
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1];SRC=OUT/'experiment_src'
CONFIG=OUT/'configs/58_baseline';SCENES=('crossing','dual','mixed','occlusion')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def protected():
 paths=[ROOT/n for n in ('config.yaml','integration_config.yaml','prediction_config.yaml','risk_config.yaml','settings.py','README.md')]
 for d in ('mpc','integration','risk','prediction','environment','sa_srm_mpc_ros','sa_srm_mpc_gazebo','sa_srm_mpc_rviz','tests'):
  paths += [p for p in (ROOT/d).rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.suffix not in ('.pyc','.mp4')]
 return {str(p.relative_to(ROOT)):sha(p) for p in paths}
def source_hashes():
 result={str(p.relative_to(OUT)):sha(p) for folder in ('experiment_src','launch_overlay','configs') for p in (OUT/folder).rglob('*') if p.is_file() and '__pycache__' not in p.parts and not p.is_symlink()}
 for name in ('prepare.py','make_manifest.py','run_suite.py','posthoc_metrics.py','stats_analyze.py','test_regression.py'):
  p=OUT/name;result[p.name]=sha(p)
 for p in (OUT/'tests').glob('*.py'):result[str(p.relative_to(OUT))]=sha(p)
 result['scene1_rtf10.world']=sha(OUT/'scene1_rtf10.world')
 return result
if __name__=='__main__':
 assert protected()==json.loads((OUT/'protected_sha256.json').read_text()),'Mainline changed'
 assert (OUT/'trials_manifest.json').exists()
 p=OUT/'frozen_source_sha256.json'
 if p.exists():assert source_hashes()==json.loads(p.read_text()),'Frozen runtime framework changed'
 else:save(p,source_hashes())
 print('Mainline and frozen uniform58 framework verified')
