#!/usr/bin/env python3
"""Record only this run's RViz window, from robot spawn through goal arrival.

Uses the existing simulation/control/perception launch without changing its
settings. The recorder reads ego odometry and lidar scenes, never obstacle truth.
Run from the project's sourced ROS environment on its X11 desktop.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import yaml

ROOT = Path(__file__).resolve().parents[2]


def stop(process):
    if process is None or process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def rviz_window(pid):
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True)
    for line in tree.splitlines():
        if 'RViz' not in line:
            continue
        match = re.search(r'0x[0-9a-fA-F]+', line)
        if not match:
            continue
        window = match.group()
        prop = subprocess.run(['xprop', '-id', window, '_NET_WM_PID'],
                              capture_output=True, text=True, check=False)
        if re.search(r'=\s*' + str(pid) + r'\s*$', prop.stdout):
            return window
    return None


def record(scene, output, port):
    dest = output / scene
    dest.mkdir(parents=True, exist_ok=True)
    video_dir = output / 'videos'
    video_dir.mkdir(parents=True, exist_ok=True)
    movie = video_dir / f'{scene}_rviz.mp4'
    if movie.exists():
        raise RuntimeError(f'Refusing to overwrite {movie}')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', port))
    env = dict(os.environ, ROS_LOG_DIR=str(dest/'ros'), GAZEBO_LOG_PATH=str(dest/'gazebo'),
               GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}', GAZEBO_MODEL_DATABASE_URI='')
    cfg = yaml.safe_load((ROOT/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz').read_text())
    cfg['Panels'] = []
    cfg['Window Geometry'] = {'Width': 1280, 'Height': 960, 'X': 25, 'Y': 40}
    cfg['Visualization Manager']['Views']['Current'].update(
        {'Distance': 15., 'Pitch': 1.38, 'Yaw': math.pi/2,
         'Focal Point': {'X': -.7, 'Y': 1.5, 'Z': 0.}})
    config_path = dest/f'{scene}_recording.rviz'
    config_path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    processes, logs = [], []
    encoder = None
    node = rclpy.create_node('rviz_video_recorder')
    odoms, scene_samples = [], []

    def odom_callback(msg):
        p = msg.pose.pose.position
        odoms.append([msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9, p.x, p.y])

    def scene_callback(msg):
        try:
            data = json.loads(msg.data)
            scene_samples.append({'stamp': data.get('stamp'), 'valid': data.get('valid'),
                                  'dynamic': len(data.get('obstacles', [])),
                                  'static': len(data.get('static_track_estimates', [])),
                                  'occlusion_count': data.get('occlusion_count', 0)})
        except (ValueError, TypeError, AttributeError):
            pass

    node.create_subscription(Odometry, '/ground_truth/odom', odom_callback, 20)
    node.create_subscription(String, '/sa_srm_mpc/perception/scene', scene_callback, 20)

    def start(cmd, name):
        handle = (dest/name).open('w')
        logs.append(handle)
        process = subprocess.Popen(cmd, cwd=ROOT, env=env, stdout=handle,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process

    def spin_until(predicate, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError(f'{scene}: launch/window exited unexpectedly')
            result = predicate()
            if result:
                return result
        raise RuntimeError(f'{scene}: startup readiness timeout')

    print('START', scene, flush=True)
    try:
        start(['ros2', 'launch', 'sa_srm_mpc_gazebo', 'lidar_visualization.launch.py',
               'odom_topic:=/ground_truth/odom', 'rviz:=false'], 'visualization.log')
        rviz = start(['rviz2', '-d', str(config_path), '--ros-args', '-p', 'use_sim_time:=true'], 'rviz.log')
        window = spin_until(lambda: rviz_window(rviz.pid), 25)
        trace = dest/'controller.jsonl'
        start(['ros2', 'launch', 'sa_srm_mpc_gazebo', 'wall_dynamic.launch.py',
               f'stage1_root:={ROOT}', f'scenario:={scene}', 'gui:=false',
               'dry_run:=false', 'shadow_mode:=false', f'trace_path:={trace}'], 'simulation.log')
        spin_until(lambda: bool(odoms), 45)
        encoder = start(['ffmpeg', '-hide_banner', '-loglevel', 'warning', '-y',
                         '-thread_queue_size', '128', '-f', 'x11grab', '-framerate', '20',
                         '-window_id', window, '-draw_mouse', '0', '-i', os.environ['DISPLAY'],
                         '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-an', '-c:v', 'libx264',
                         '-threads', '2', '-preset', 'veryfast', '-crf', '19',
                         '-pix_fmt', 'yuv420p', '-r', '20', '-movflags', '+faststart', str(movie)], 'ffmpeg.log')
        begin = time.monotonic()
        first_odom = odoms[-1]
        goal_event, goal_wall = None, None
        offset, last_report = 0, begin
        while time.monotonic() - begin < 180:
            rclpy.spin_once(node, timeout_sec=.05)
            if any(p.poll() is not None for p in processes):
                raise RuntimeError(f'{scene}: recording process exited')
            if trace.exists():
                with trace.open() as stream:
                    stream.seek(offset)
                    while True:
                        line_start = stream.tell()
                        line = stream.readline()
                        if not line or not line.endswith('\n'):
                            offset = line_start
                            break
                        try:
                            event = json.loads(line)
                        except ValueError:
                            continue
                        if event.get('event') == 'goal_reached' and goal_event is None:
                            goal_event, goal_wall = event, time.monotonic()
                            print('GOAL', scene, event.get('ros'), flush=True)
            if goal_wall and time.monotonic() - goal_wall >= 6 and time.monotonic() - begin >= 25:
                break
            if time.monotonic() - last_report > 20:
                print('RECORDING', scene, round(time.monotonic()-begin), 'seconds', flush=True)
                last_report = time.monotonic()
        stop(encoder)
        if encoder.returncode not in (0, 255):
            raise RuntimeError(f'{scene}: encoder returned {encoder.returncode}')
        processes.remove(encoder)
        encoder = None
        probe = subprocess.check_output(['ffprobe', '-v', 'error', '-show_entries',
                                         'format=duration:stream=width,height,r_frame_rate,nb_frames',
                                         '-of', 'json', str(movie)], text=True)
        stats = {'scene': scene, 'movie': str(movie), 'goal_reached': goal_event,
                 'first_odom': first_odom, 'last_odom': odoms[-1], 'odom_samples': len(odoms),
                 'max_dynamic_tracks': max((s['dynamic'] for s in scene_samples), default=0),
                 'max_static_tracks': max((s['static'] for s in scene_samples), default=0),
                 'max_occlusion_count': max((s['occlusion_count'] for s in scene_samples), default=0),
                 'media': json.loads(probe), 'camera': cfg['Visualization Manager']['Views']['Current']}
        (dest/'recording.json').write_text(json.dumps(stats, indent=2) + '\n')
        (dest/'perception_summary.json').write_text(json.dumps(scene_samples, indent=2) + '\n')
        if not goal_event:
            raise RuntimeError(f'{scene}: recorded but goal was not reached within 180 seconds')
        if math.hypot(odoms[-1][1] - first_odom[1], odoms[-1][2] - first_odom[2]) < 3:
            raise RuntimeError(f'{scene}: insufficient robot motion')
        print('DONE', scene, movie, flush=True)
    finally:
        for process in reversed(processes):
            stop(process)
        for handle in logs:
            handle.close()
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenes', nargs='*', choices=['crossing', 'mixed', 'dual', 'occlusion'],
                        default=['crossing', 'mixed', 'dual', 'occlusion'])
    parser.add_argument('--output', type=Path, default=ROOT/'results/50_rviz_videos_20261127')
    parser.add_argument('--domain', type=int, default=229, choices=range(228, 233))
    parser.add_argument('--gazebo-port', type=int, default=11475)
    args = parser.parse_args()
    args.output = args.output.resolve()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
                      OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    args.output.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_LOG_DIR'] = str(args.output/'recorder_ros')
    rclpy.init()
    try:
        for scene in args.scenes:
            record(scene, args.output, args.gazebo_port)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
