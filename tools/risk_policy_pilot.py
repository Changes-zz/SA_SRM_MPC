"""Paired *offline* pilot for theta policies, not a Gazebo acceptance test."""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.settings import load_config
from integration.simulation import run_simulation, save_run


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--seeds', type=int, nargs='+', default=[17, 42])
    parser.add_argument('--max-steps', type=int, default=150)
    args = parser.parse_args()
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=False)
    base = load_config()
    scene = {'initial_state': [0., 0., 0., 0.], 'goal': [2., 0.],
             'obstacles': [[1.2, -1.0, 0., .12]]}
    results = []
    for std in (.05, .15):
        for seed in args.seeds:
            for name, fixed_theta in [('expected', 0.), ('fixed_2', 2.), ('adaptive', None)]:
                cfg = deepcopy(base)
                cfg['filter']['measurement_std'] = std
                cfg['simulation']['measurement_seed'] = seed
                cfg['simulation']['sampling_seed'] = seed + 10000
                cfg['simulation']['max_steps'] = args.max_steps
                cfg['base'].simulation['max_steps'] = args.max_steps
                if fixed_theta is not None:
                    cfg['risk']['fixed_theta'] = fixed_theta
                run = run_simulation(cfg, scene)
                run_dir = out / f'std_{std:.2f}_seed_{seed}_{name}'
                save_run(run, cfg, scene, run_dir)
                states, controls = run.arrays['states'], run.arrays['controls']
                row = {'policy': name, 'measurement_std': std, 'seed': seed, **run.summary,
                       'trajectory_length': float(np.linalg.norm(np.diff(states[:, :2], axis=0), axis=1).sum()),
                       'control_change_squared': float(np.square(np.diff(controls, axis=0)).sum()),
                       'theta_min_observed': float(run.arrays['theta'].min()) if run.arrays['theta'].size else None,
                       'theta_max_observed': float(run.arrays['theta'].max()) if run.arrays['theta'].size else None}
                results.append(row)
                print(json.dumps(row, ensure_ascii=False), flush=True)
    (out/'summary.json').write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding='utf-8')


if __name__ == '__main__':
    main()
