"""Launch and record the isolated demo while an independent observer audits it."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]


def stop(process):
    if process is not None and process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=8)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=150.)
    parser.add_argument('--display', default=':1')
    parser.add_argument('--size', default='2560x1600')
    parser.add_argument('--scenario', choices=('head_on', 'mixed', 'dual'), default='head_on')
    parser.add_argument('--speed', type=float, default=None)
    parser.add_argument('--domain', choices=tuple(str(x) for x in range(228, 233)), default='229')
    parser.add_argument('--gazebo-port', type=int, default=11446)
    args = parser.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=args.domain,
               GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.gazebo_port}', ROS_LOG_DIR=str(output/'ros_logs'),
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    launch = recorder = None
    stage_root = ROOT
    launch_args = []
    observer_args = []
    if args.scenario == 'mixed':
        stage_root = output/'config_root'
        subprocess.run([sys.executable, str(ROOT/'tools/prepare_mixed_demo.py'), '--output', str(stage_root)],
                       check=True, stdout=subprocess.DEVNULL, env=env)
        launch_args = ['scene:=crossing', 'goal_x:=2.0', 'goal_y:=0.0', 'static_cylinder:=1.65,0.6,0.2']
        observer_args = ['--initial-goal', '2', '0', '--single-goal', '--static', '1.65', '.6', '.2']
    elif args.scenario == 'dual':
        launch_args = ['scene:=dual', 'goal_x:=1.0', 'goal_y:=0.0', f'speed_limit:={args.speed if args.speed is not None else .12}']
        observer_args = ['--initial-goal', '1', '0', '--single-goal', '--dual']
    with (output/'launch.log').open('w') as log, (output/'record.log').open('w') as record_log:
        try:
            launch = subprocess.Popen(['ros2', 'launch', 'sa_srm_mpc_gazebo', 'r3_demo.launch.py',
                f'stage1_root:={stage_root}', f'trace_path:={output / "controller.jsonl"}', *launch_args],
                stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            recorder = subprocess.Popen(['ffmpeg', '-nostdin', '-y', '-loglevel', 'warning', '-f', 'x11grab',
                '-video_size', args.size, '-framerate', '8', '-i', args.display, '-vf', 'scale=1280:-2',
                '-c:v', 'libx264', '-preset', 'ultrafast', '-crf', '24', str(output/'demo.mp4')],
                stdout=record_log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
            with (output/'observer.log').open('w') as obs_log:
                subprocess.run([sys.executable, str(ROOT/'tools/verify_interactive_demo.py'), '--output', str(output),
                                '--seconds', str(args.seconds), *observer_args], env=env, stdout=obs_log, stderr=subprocess.STDOUT,
                               timeout=args.seconds+15, check=False)
            time.sleep(2)
        finally:
            stop(launch)
            stop(recorder)


if __name__ == '__main__':
    main()
