from pathlib import Path
import json, shutil, hashlib, yaml
OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
REF=ROOT/'results/62_crossing_horizon_sweep_20261202'
def save(p,x): p.write_text(json.dumps(x,indent=2)+'\n')
def setup():
    protected=json.loads((REF/'protected_sha256.json').read_text())
    hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in protected}
    if (OUT/'protected_sha256.json').exists():
        assert hashes==json.loads((OUT/'protected_sha256.json').read_text())
        return
    save(OUT/'protected_sha256.json',hashes)
    shutil.copytree(REF/'experiment_src',OUT/'experiment_src',ignore=shutil.ignore_patterns('__pycache__'))
    shutil.copytree(REF/'launch_overlay',OUT/'launch_overlay',symlinks=True)
    p=OUT/'experiment_src/sa_srm_mpc_ros/node.py'
    p.write_text(p.read_text().replace("model['dt'] not in (.1, .2)","model['dt'] not in (.1, .15, .2)").replace('dt=0.1 or 0.2','dt=0.1, 0.15 or 0.2'))
    for dt in (.1,.15,.2):
        dest=OUT/'configs'/f'dt{dt:.2f}';dest.mkdir(parents=True)
        for name in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
            cfg=yaml.safe_load((ROOT/name).read_text());cfg['model'].update(dt=dt,horizon=20)
            (dest/name).write_text(yaml.safe_dump(cfg,sort_keys=False))
        lidar=yaml.safe_load((ROOT/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml').read_text())
        lidar['bridge'].update(horizon=20,sample_period=dt)
        (dest/'lidar_config.yaml').write_text(yaml.safe_dump(lidar,sort_keys=False))
        for name in ('mpc','prediction','risk','environment','settings.py','sa_srm_mpc_ros','sa_srm_mpc_gazebo'):
            (dest/name).symlink_to(ROOT/name)
        (dest/'integration').symlink_to(OUT/'experiment_src/integration')
    shutil.copyfile(REF/'worlds/scene1_rtf10.world',OUT/'scene1_rtf10.world')
if __name__=='__main__': setup()
