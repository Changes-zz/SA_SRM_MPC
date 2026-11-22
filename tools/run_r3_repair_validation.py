"""Isolated bounded closed-loop checks for dual-0.4 and mixed R3 scenes."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--scene', choices=('dual', 'mixed'), required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=90.)
    parser.add_argument('--gui', action='store_true')
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='232',
               GAZEBO_MASTER_URI='http://127.0.0.1:11450', ROS_LOG_DIR=str(out/'ros_logs'),
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    if args.scene == 'mixed':
        root = out/'config_root'
        subprocess.run([sys.executable, str(ROOT/'tools/prepare_mixed_demo.py'), '--output', str(root)],
                       check=True, env=env, stdout=subprocess.DEVNULL)
        goal, scene, extra = '2.0', 'crossing', ['static_cylinder:=1.65,0.6,0.2']
        observe = ['--initial-goal', '2', '0', '--static', '1.65', '.6', '.2']
    else:
        root, goal, scene, extra = ROOT, '1.0', 'dual', []
        observe = ['--initial-goal', '1', '0', '--dual']
    with (out/'launch.log').open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'sa_srm_mpc_gazebo', 'r3_demo.launch.py',
            f'stage1_root:={root}', f'trace_path:={out/"controller.jsonl"}', f'scene:={scene}',
            f'goal_x:={goal}', 'goal_y:=0.0', 'speed_limit:=0.4', 'solve_budget:=0.15',
            f'gui:={str(args.gui).lower()}', f'rviz:={str(args.gui).lower()}', *extra], env=env, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True)
        try:
            with (out/'observer.log').open('w') as observer:
                subprocess.run([sys.executable, str(ROOT/'tools/verify_interactive_demo.py'), '--output', str(out),
                    '--seconds', str(args.seconds), '--single-goal', *observe], env=env, stdout=observer,
                    stderr=subprocess.STDOUT, timeout=args.seconds+10, check=False)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=8)


if __name__ == '__main__':
    main()
