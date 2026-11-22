"""Run the isolated single static+dynamic physical-cylinder trial."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--config-root', required=True)
    parser.add_argument('--seconds', type=float, default=100.)
    args = parser.parse_args()
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='230',
               GAZEBO_MASTER_URI='http://127.0.0.1:11447', ROS_LOG_DIR=str(out/'ros_logs'),
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    with (out/'launch.log').open('w') as log:
        process = subprocess.Popen(['ros2', 'launch', 'sa_srm_mpc_gazebo', 'r3_demo.launch.py',
            f'stage1_root:={Path(args.config_root).resolve()}', f'trace_path:={out / "controller.jsonl"}',
            'scene:=crossing', 'goal_x:=2.0', 'goal_y:=0.0', 'static_cylinder:=1.65,0.6,0.2',
            'gui:=false', 'rviz:=false'], env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            with (out/'observer.log').open('w') as observer:
                subprocess.run([sys.executable, str(ROOT/'tools/verify_interactive_demo.py'), '--output', str(out),
                    '--seconds', str(args.seconds), '--initial-goal', '2', '0', '--single-goal',
                    '--static', '1.65', '.6', '.2'], env=env, stdout=observer, stderr=subprocess.STDOUT,
                    timeout=args.seconds+10, check=False)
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
