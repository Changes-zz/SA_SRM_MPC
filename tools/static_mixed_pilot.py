"""Repeat the idealized static/dynamic pilot; this is not a Gazebo test."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.settings import load_config
from integration.simulation import run_simulation, save_run


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    output = Path(args.output)
    output.mkdir(parents=True, exist_ok=False)
    config = load_config()
    config['simulation']['max_steps'] = 300
    config['base'].limits['speed'] = [0., .4]
    scene = {'initial_state': [0., 0., 0., 0.], 'goal': [2., 0.],
             'obstacles': [[1.1, -1.5, 0., .12]], 'static_obstacles': [[1.65, .6, .2]]}
    run = run_simulation(config, scene)
    save_run(run, config, scene, output)
    print(run.summary)


if __name__ == '__main__':
    main()
