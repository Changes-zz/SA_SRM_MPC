"""Repeat the 12 nominal + 4 impaired Gazebo trials in a NEW directory.

Source ROS Humble, perception_ws and runtime_ros overlays before running.
The suite refuses to overwrite existing nonempty trial directories.
"""
from pathlib import Path
import argparse
import os
import subprocess
import sys

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'tools/scene_video'))
from view_session import allocate


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists() and any(output.iterdir()):
        parser.error('--output must be new or empty')
    output.mkdir(parents=True, exist_ok=True)
    domain, port, locks = allocate(REPO / 'runtime_ros/log/view_sessions')
    try:
        for group, reps, extra in [('nominal', 3, []), ('impaired', 1, ['--impaired'])]:
            subprocess.run([
                sys.executable, str(REPO / 'sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py'),
                '--output', str(output / group), '--repetitions', str(reps),
                '--domain', str(domain), '--port', str(port), '--continue-after-failure', *extra,
            ], check=True, cwd=REPO,
                env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
    finally:
        for lock in locks:
            lock.close()


if __name__ == '__main__':
    main()
