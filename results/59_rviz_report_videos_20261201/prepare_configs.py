"""Create horizon comparison copies without modifying production configuration."""
from pathlib import Path
import yaml
ROOT = Path(__file__).resolve().parents[2]
OUTPUT = Path(__file__).resolve().parent

def prepare():
    for steps in (20, 30):
        dest = OUTPUT/'comparison_configs'/f'horizon_{steps}'
        if dest.exists():
            continue
        dest.mkdir(parents=True)
        for name in ('mpc','environment','prediction','risk','integration',
                     'sa_srm_mpc_ros','sa_srm_mpc_gazebo','settings.py'):
            (dest/name).symlink_to(ROOT/name, target_is_directory=(ROOT/name).is_dir())
        for name in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
            cfg = yaml.safe_load((ROOT/name).read_text())
            cfg['model']['horizon'] = steps
            (dest/name).write_text(yaml.safe_dump(cfg, sort_keys=False))
        lidar = yaml.safe_load((ROOT/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml').read_text())
        lidar['bridge'].update(horizon=steps, sample_period=.1)
        (dest/'lidar_config.yaml').write_text(yaml.safe_dump(lidar, sort_keys=False))

if __name__ == '__main__':
    prepare()
