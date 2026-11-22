"""Create an isolated configuration root for the single static-cylinder trial."""
import argparse
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    for name in ('mpc', 'integration', 'prediction', 'risk', 'environment', 'sa_srm_mpc_ros', 'settings.py'):
        (out/name).symlink_to(ROOT/name, target_is_directory=(ROOT/name).is_dir())
    (out/'config.yaml').write_text((ROOT/'config.yaml').read_text())
    cfg = yaml.safe_load((ROOT/'integration_config.yaml').read_text())
    cfg['static_obstacles'] = [[1.65, .6, .2]]
    # Additional knot margin for Jackal tracking error; the configured
    # physical clearance d_min itself stays unchanged.
    cfg['safety']['static_knot_margin'] = .10
    (out/'integration_config.yaml').write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False))
    print(out)


if __name__ == '__main__':
    main()
