"""Create isolated sources; never write through a reference symlink."""
from pathlib import Path
import hashlib,json,shutil,subprocess,os,difflib
P=Path(__file__).resolve().parent; ROOT=P.parents[1]; B=P.parent/'67_statistical_eval_framework_20261204'
os.environ['PYTHONDONTWRITEBYTECODE']='1'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):p.write_text(json.dumps(v,indent=2,ensure_ascii=False)+'\n')
def inventory():
 folders=['integration','mpc','prediction','risk','environment','sa_srm_mpc_ros','sa_srm_mpc_gazebo','tests']+[str(p.relative_to(ROOT)) for p in ROOT.glob('results/6[7-9]*')]+[str(p.relative_to(ROOT)) for p in ROOT.glob('results/70*')]
 files={}
 for d in folders:
  for p in (ROOT/d).rglob('*'):
   if p.is_symlink():files[str(p.relative_to(ROOT))]='link:'+str(p.readlink())
   elif p.is_file():files[str(p.relative_to(ROOT))]=sha(p)
 for p in ROOT.glob('*'):
  if p.is_file() and not p.is_symlink():files[p.name]=sha(p)
 return {'folders':folders,'files':files,'tracked_status':subprocess.check_output(['git','--no-optional-locks','status','--short','--untracked-files=no'],cwd=ROOT,text=True)}
def protected_check():
 ref=json.loads((B/'protected_sha256.json').read_text());actual={k:sha(ROOT/k) for k in ref};assert actual==ref;return len(ref)
def freeze():
 result={str(p.relative_to(P)):('link:'+str(p.readlink()) if p.is_symlink() else sha(p)) for folder in ['experiment_src','configs','launch_overlay'] for p in (P/folder).rglob('*') if p.is_symlink() or p.is_file() and '__pycache__' not in p.parts}
 save(P/'frozen_source_sha256.json',{'protected_manifest_sha256':sha(B/'protected_sha256.json'),'protected_entries':protected_check(),'files':result})
 diffs=[]
 for old,new in [(B/'experiment_src',P/'experiment_src'),(B/'configs/58_baseline',P/'configs/71_fixed')]:
  for f in new.rglob('*'):
   rel=f.relative_to(new);other=old/rel
   if f.is_file() and not f.is_symlink() and other.is_file() and '__pycache__' not in f.parts:
    try:a=other.read_text();b=f.read_text()
    except UnicodeError:continue
    if a!=b:diffs.extend(difflib.unified_diff(a.splitlines(True),b.splitlines(True),fromfile='67/'+str(rel),tofile='71/'+str(rel)))
 (P/'fixes_vs_67.patch').write_text(''.join(diffs))
if __name__=='__main__':
 protected_check()
 if not (P/'input_snapshot.json').exists():save(P/'input_snapshot.json',inventory())
 for d in ['tmp','ros_home','mpl','pytest_cache','logs']: (P/d).mkdir(exist_ok=True)
 if not (P/'experiment_src').exists():shutil.copytree(B/'experiment_src',P/'experiment_src',symlinks=True,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
 if not (P/'configs/71_fixed').exists():shutil.copytree(B/'configs/58_baseline',P/'configs/71_fixed',symlinks=True)
 if not (P/'launch_overlay').exists():shutil.copytree(B/'launch_overlay',P/'launch_overlay',symlinks=True)
 for name in ['integration','mpc','sa_srm_mpc_ros']:
  f=P/'configs/71_fixed'/name
  if f.is_symlink():f.unlink()
  f.symlink_to(P/'experiment_src'/('tool_root' if name=='sa_srm_mpc_ros' else name),target_is_directory=True)
 f=P/'experiment_src/tool_root/tools'
 if f.is_symlink():f.unlink()
 f.symlink_to(P/'experiment_src/scene_tools',target_is_directory=True)
 freeze();print('Isolated 71 ready; protected files:',protected_check())
