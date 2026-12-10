from pathlib import Path
import json,hashlib,subprocess,shutil,os
P=Path(__file__).resolve().parent;R=P.parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False)+'\n')
def main():
 assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=R,text=True).strip()=='0841bbeb49f18f0a405f744d948e733063c74faf'
 assert not subprocess.check_output(['git','diff','--no-ext-diff','HEAD'],cwd=R)
 if not (P/'tracked_snapshot.json').exists():
  names=subprocess.check_output(['git','ls-files','-z'],cwd=R).decode().split('\0');save(P/'tracked_snapshot.json',{n:sha(R/n) for n in names if n and (R/n).is_file()})
 for name in ['tmp','ros_home','cache','mpl','session_locks','runs','videos','previews','panels','logs']:(P/name).mkdir(exist_ok=True)
 manifest=[]
 for family,reference,variants,seed in [('horizon','73_horizon_comparison_v2_20261206',['T2.0_u010','T3.0_nu','T3.2_nu','T4.0_nu'],1),('blackout','77_pareto_and_triggered_blackout_20261206',['adaptive','theta0','no_srm'],5)]:
  old=R/'results'/reference;src=P/('experiment_src_'+family)
  if not src.exists():shutil.copytree(old/'experiment_src',src,symlinks=False,ignore=shutil.ignore_patterns('__pycache__','*.pyc','build','install','log'))
  pkg=src/'sa_srm_mpc_ros' if family=='horizon' else src/'sa_srm_mpc_ros/sa_srm_mpc_ros'
  tools=pkg/'tools'
  if tools.is_dir() and not tools.is_symlink():shutil.rmtree(tools)
  elif tools.is_symlink():tools.unlink()
  tools.symlink_to(src/'scene_tools',target_is_directory=True)
  if not (P/('launch_'+family)).exists():shutil.copytree(old/'launch_overlay',P/('launch_'+family),symlinks=True)
  entries=json.loads((old/('trials_manifest.json' if family=='horizon' else 'tier2_manifest.json')).read_text())['entries']
  for variant in variants:
   cfg=P/'configs'/family/variant
   if not cfg.exists():
    cfg.mkdir(parents=True)
    for name in ['config.yaml','integration_config.yaml','prediction_config.yaml','lidar_config.yaml']:shutil.copyfile(old/'configs'/variant/name,cfg/name)
    for name in ['integration','mpc','prediction','risk','environment']: (cfg/name).symlink_to(src/name,target_is_directory=True)
    (cfg/'settings.py').symlink_to(src/'settings.py');(cfg/'sa_srm_mpc_ros').symlink_to(pkg,target_is_directory=True);(cfg/'sa_srm_mpc_gazebo').symlink_to(R/'sa_srm_mpc_gazebo',target_is_directory=True)
   cell=next(x for x in entries if x['scenario']=='crossing' and x['group']=='impaired' and x['seed_id']==seed and x['variant']==variant)
   manifest.append(dict(family=family,source_manifest=str(old/('trials_manifest.json' if family=='horizon' else 'tier2_manifest.json')),entry=cell))
 shutil.copyfile(R/'results/73_horizon_comparison_v2_20261206/posthoc_metrics.py',P/'posthoc_metrics.py')
 shutil.copyfile(R/'results/73_horizon_comparison_v2_20261206/scene1_rtf10.world',P/'scene1_rtf10.world')
 save(P/'recording_manifest.json',dict(commit='0841bbe',tag='v2.0-paper-base',requested_rtf=1.,fps=20,entries=manifest))
 source={str(f.relative_to(P)):sha(f) for folder in ['experiment_src_horizon','experiment_src_blackout','configs'] for f in (P/folder).rglob('*') if f.is_file() and not f.is_symlink() and '__pycache__' not in f.parts}
 save(P/'frozen_inputs_sha256.json',source);print('Prepared 7 live recordings, copied sources, unchanged configurations and tracked-file receipt')
if __name__=='__main__':main()
