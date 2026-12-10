from pathlib import Path
import json,shutil,yaml,hashlib
OUT=Path(__file__).resolve().parent; ROOT=OUT.parents[1]; SRC=OUT/'experiment_src'
e67=OUT.parent/'67_statistical_eval_framework_20261204';e73=OUT.parent/'73_horizon_comparison_v2_20261206'
shutil.copytree(e67/'experiment_src/scene_tools',SRC/'scene_tools',dirs_exist_ok=True,symlinks=False)
shutil.copytree(e73/'launch_overlay',OUT/'launch_overlay',dirs_exist_ok=True,symlinks=True)
shutil.copyfile(e67/'scene1_rtf10.world',OUT/'scene1_rtf10.world')
shutil.copyfile(e67/'posthoc_metrics.py',OUT/'posthoc_metrics.py')
package=SRC/'sa_srm_mpc_ros/sa_srm_mpc_ros'; (package/'tools').symlink_to(SRC/'scene_tools',target_is_directory=True)
entries=json.loads((e67/'trials_manifest.json').read_text())['entries'];entries=sorted([x for x in entries if x['group']=='impaired' and x['scenario']=='crossing' and x['seed_id'] in range(6)],key=lambda x:x['seed_id']);assert len(entries)==6
variants=['adaptive','theta0','theta5','no_srm'];allentries=[]
for e in entries:
 for variant in variants: allentries.append(dict(e,variant=variant,trial_id=f"crossing_seed{e['seed_id']:02d}_impaired_{variant}"))
(OUT/'tier2_manifest.json').write_text(json.dumps({'source_sha256':hashlib.sha256((e67/'trials_manifest.json').read_bytes()).hexdigest(),'variants':variants,'blackout':'7.0,0.55,-60,60;8.0,0.55,-60,60','entries':allentries},indent=2)+'\n')
for v in variants:
 d=OUT/'configs'/v;d.mkdir(parents=True,exist_ok=True)
 for file in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
  cfg=yaml.safe_load((SRC/file).read_text())
  if file=='integration_config.yaml':
   if v=='no_srm':cfg['risk']['weight']=0.
   if v in ('theta0','theta5'):cfg['risk']['fixed_theta']=float(v[-1])
  (d/file).write_text(yaml.safe_dump(cfg,sort_keys=False))
 lidar=yaml.safe_load((SRC/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml').read_text());lidar['bridge'].update(horizon=20,sample_period=.1)
 (d/'lidar_config.yaml').write_text(yaml.safe_dump(lidar,sort_keys=False))
 for name in ('mpc','integration','prediction','risk','environment','settings.py','sa_srm_mpc_gazebo'):
  (d/name).symlink_to(SRC/name,target_is_directory=(SRC/name).is_dir())
 (d/'sa_srm_mpc_ros').symlink_to(package,target_is_directory=True)
print('Prepared',len(allentries),'matched Gazebo cells')
