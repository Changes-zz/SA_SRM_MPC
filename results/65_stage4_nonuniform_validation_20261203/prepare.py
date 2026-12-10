"""Stage 4 immutable experiment paths and main-workspace protection."""
from pathlib import Path
import hashlib,json,subprocess
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1];SRC=OUT/'experiment_src'
STAGE3=ROOT/'results/64_nonuniform_n20_eval_20261202'
REF=ROOT/'results/58_fragmented_lidar_geometry_20261129'
PROFILE='nu_8x010_12x020'
PROFILES={'uniform_2.0s':[.1]*20,PROFILE:[.1]*8+[.2]*12,'nu_6x010_14x020':[.1]*6+[.2]*14}
SCENES=('crossing','dual','mixed','occlusion')
def save(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def protected():
 paths=[ROOT/n for n in ('config.yaml','integration_config.yaml','prediction_config.yaml','risk_config.yaml','settings.py','README.md')]
 for d in ('mpc','integration','risk','prediction','environment','sa_srm_mpc_ros','sa_srm_mpc_gazebo','sa_srm_mpc_rviz','tests'):
  paths += [p for p in (ROOT/d).rglob('*') if p.is_file() and '__pycache__' not in p.parts and p.suffix not in ('.pyc','.mp4')]
 return {str(p.relative_to(ROOT)):sha(p) for p in paths}
def source_hashes():return {str(p.relative_to(SRC)):sha(p) for p in SRC.rglob('*.py') if '__pycache__' not in p.parts}
if __name__=='__main__':
 assert protected()==json.loads((OUT/'protected_sha256.json').read_text())
 assert source_hashes()==json.loads((OUT/'frozen_source_sha256.json').read_text())
 print('Protected main and frozen Stage 4 candidate verified')
