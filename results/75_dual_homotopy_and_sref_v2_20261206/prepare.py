from pathlib import Path
import os, yaml
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
SRC=OUT/'experiment_src'
PROFILES={'T2.0_u010':[.1]*20,'T3.0_nu':[.1]*10+[.2]*10,'T3.2_nu':[.1]*8+[.2]*12,'T4.0_nu':[.1]*3+[.2]*14+[.3]*3}
if __name__=='__main__':
 for name in ('prediction','risk','environment','settings.py','config.yaml','integration_config.yaml','prediction_config.yaml'):
  p=SRC/name
  if not p.exists(): p.symlink_to(ROOT/name,target_is_directory=(ROOT/name).is_dir())
 for profile,h in PROFILES.items():
  d=OUT/'configs'/profile;d.mkdir(parents=True,exist_ok=True)
  for name in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
   cfg=yaml.safe_load((ROOT/name).read_text())
   cfg['model'].update(dt=.1,horizon=20)
   if profile!='T2.0_u010':cfg['model']['dt_schedule']=h
   (d/name).write_text(yaml.safe_dump(cfg,sort_keys=False))
  lidar=yaml.safe_load((ROOT/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml').read_text());lidar['bridge'].update(horizon=20,sample_period=.1)
  (d/'lidar_config.yaml').write_text(yaml.safe_dump(lidar,sort_keys=False))
  for name in ('mpc','integration','prediction','risk','environment','settings.py','sa_srm_mpc_ros'):
   (d/name).symlink_to(SRC/name,target_is_directory=(SRC/name).is_dir())
  (d/'sa_srm_mpc_gazebo').symlink_to(ROOT/'sa_srm_mpc_gazebo',target_is_directory=True)
