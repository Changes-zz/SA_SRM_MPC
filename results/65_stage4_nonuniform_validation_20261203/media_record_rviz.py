#!/usr/bin/env python3
"""Record only this run's RViz window, from robot spawn through goal arrival.

Uses the existing simulation/control/perception launch with explicit trial
settings. Display and control consume lidar estimates only; an independent
evaluation observer records simulator truth to disk for offline clearance audits.
Run from the project's sourced ROS environment on its X11 desktop.
"""
import argparse
import hashlib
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
OUT = Path(__file__).resolve().parent
SRC = OUT/'experiment_src'
import sys
sys.path.insert(0,str(ROOT/'tools/scene_video'))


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


def record(scene, output, port, *, mpc_root=ROOT, speed_limit=.28,
           lidar_config=None, max_seconds=180., prediction_steps=20):
    dest = output / scene
    dest.mkdir(parents=True, exist_ok=False)
    video_dir = output / 'videos'
    video_dir.mkdir(parents=True, exist_ok=True)
    movie = video_dir / f'{scene}_rviz.mp4'
    if movie.exists():
        raise RuntimeError(f'Refusing to overwrite {movie}')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', port))
    env = dict(os.environ, ROS_LOG_DIR=str(dest/'ros'), GAZEBO_LOG_PATH=str(dest/'gazebo'),
               GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}', GAZEBO_MODEL_DATABASE_URI='')
    lidar_config = lidar_config or ROOT/'sa_srm_mpc_gazebo/config/lidar_wall_dynamic.yaml'
    env['PYTHONPATH']=str(SRC)+':'+str(ROOT)+':'+env.get('PYTHONPATH','')
    env['AMENT_PREFIX_PATH']=str(OUT/'launch_overlay')+':'+env.get('AMENT_PREFIX_PATH','')
    env['CASTOR_EXP_RTF']='1.0'
    from ament_index_python.packages import get_package_prefix
    env['CASTOR_EXP_GAZEBO_PLUGIN_PATH']=str(Path(get_package_prefix('sa_srm_mpc_gazebo'))/'lib')
    integration = yaml.safe_load((mpc_root/'integration_config.yaml').read_text())
    dt, horizon = integration['model']['dt'], integration['model']['horizon']
    schedule=integration['model'].get('dt_schedule',[dt]*horizon)
    total_horizon=round(sum(schedule),9)
    nonuniform=any(abs(h-dt)>1e-12 for h in schedule)
    prediction_steps=int(round(total_horizon/dt))
    lidar = yaml.safe_load(lidar_config.read_text())
    if (lidar['bridge'].get('horizon', 20) != horizon or
            abs(lidar['bridge'].get('sample_period', .1)-dt) > 1e-12):
        raise ValueError('Controller, lidar and displayed prediction horizons must match')
    sources = [p for folder in ('integration', 'mpc', 'prediction', 'risk', 'environment',
               'sa_srm_mpc_ros/sa_srm_mpc_ros') for p in (ROOT/folder).glob('*.py')]
    sources += [ROOT/'config.yaml', ROOT/'integration_config.yaml', Path(__file__)]
    (dest/'observer_source_sha256.json').write_text(json.dumps({str(p.relative_to(ROOT)):
        hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}, indent=2)+'\n')
    for name in ('config.yaml', 'integration_config.yaml'):
        (dest/('mpc_'+name)).write_bytes((mpc_root/name).read_bytes())
    (dest/'lidar_config.yaml').write_bytes(lidar_config.read_bytes())
    (dest/'map.txt').write_bytes((ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt').read_bytes())
    (dest/'controller_source_sha256.json').write_bytes((OUT/'frozen_source_sha256.json').read_bytes())
    trial = dict(scene='scene1', scenario=scene, mode='motion', spawn=[0., -1.], goal=[0., 4.],
                 yaw=math.pi/2, speed_limit_mps=speed_limit, robot_radius_m=.3,
                 mpc_root=str(mpc_root), dt=dt, horizon=horizon, horizon_s=total_horizon, dt_schedule=schedule, visual_prediction_fine_steps=prediction_steps,
                 acceleration_std=lidar['bridge']['acceleration_std'],
                 ros_domain=int(os.environ['ROS_DOMAIN_ID']), gazebo_port=port,
                 scan_impairment=dict(noise_std_m=0., delay_sim_s=0., seed=1))
    (dest/'trial.json').write_text(json.dumps(trial, indent=2)+'\n')
    cfg = yaml.safe_load((ROOT/'sa_srm_mpc_gazebo/config/lidar_scene_view.rviz').read_text())
    cfg['Panels'] = []
    cfg['Window Geometry'] = {'Width': 1920, 'Height': 1080, 'X': 25, 'Y': 40}
    for display in cfg['Visualization Manager']['Displays']:
        if display.get('Class')=='sa_srm_mpc_rviz/CostHUD':display.update(Width=940,Top=62,Left=960)
        if display.get('Name')=='MPC cost breakdown':display['Enabled']=False
        if display.get('Class')=='rviz_default_plugins/Path':display['Name']=f'Robot MPC forecast {total_horizon:.1f} s'
    cfg['Visualization Manager']['Views']['Current'].update(
        {'Distance': 15., 'Pitch': 1.38, 'Yaw': math.pi/2,
         'Focal Point': {'X': -4.0, 'Y': 1.5, 'Z': 0.}})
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
               'odom_topic:=/ground_truth/odom', 'rviz:=false',
               f'prediction_steps:={prediction_steps}'], 'visualization.log')
        rviz = start(['rviz2', '-d', str(config_path), '--ros-args', '-p', 'use_sim_time:=true'], 'rviz.log')
        window = spin_until(lambda: rviz_window(rviz.pid), 25)
        trace = dest/'controller.jsonl'
        # Independent observer only: truth is recorded for offline clearance
        # auditing, never passed into perception, visualization or the controller.
        names = ['r3_a'] + (['r3_b'] if scene == 'dual' else [])
        if scene == 'mixed':
            names += ['r3_static']
        start(['/usr/bin/python3', str(ROOT/'sa_srm_mpc_ros/tools/moving_lidar_record.py'),
               '--output', str(dest/'recording.jsonl'), '--names', *names,
               '--seconds', str(max_seconds+90)], 'recorder.log')
        start(['ros2', 'launch', 'sa_srm_mpc_gazebo', 'wall_dynamic.launch.py',
               f'stage1_root:={mpc_root}', f'scenario:={scene}', 'gui:=false',
               f'speed_limit:={speed_limit}', f'lidar_config:={lidar_config}',
               'dry_run:=false', 'shadow_mode:=false', f'trace_path:={trace}'], 'simulation.log')
        if nonuniform:
            start(['/usr/bin/python3',str(OUT/'media_hud_bridge.py'),'--trace',str(trace),'--receipts',str(dest/'hud_receipts.jsonl')], 'hud_bridge.log')
        spin_until(lambda: bool(odoms), 45)
        label='3.2s NONUNIFORM 8x0.10 + 12x0.20' if nonuniform else '58 POLICY - UNIFORM 2.0s'
        title = f'{scene.upper()} | {label} | vmax={speed_limit:.2f}m/s | RTF=1.0 | separate display run'
        filters = ('pad=ceil(iw/2)*2:ceil(ih/2)*2,'
                   'drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:'
                   f"text='{title}':x=20:y=16:fontsize=22:fontcolor=white:box=1:boxcolor=black@0.75")
        encoder = start(['ffmpeg', '-hide_banner', '-loglevel', 'warning', '-y',
                         '-thread_queue_size', '128', '-f', 'x11grab', '-framerate', '20',
                         '-window_id', window, '-draw_mouse', '0', '-i', os.environ['DISPLAY'],
                         '-vf', filters, '-an', '-c:v', 'libx264',
                         '-threads', '2', '-preset', 'veryfast', '-crf', '19',
                         '-pix_fmt', 'yuv420p', '-r', '20', '-movflags', '+faststart', str(movie)], 'ffmpeg.log')
        begin = time.monotonic()
        first_odom = odoms[-1]
        goal_event, goal_wall = None, None
        offset, last_report = 0, begin
        preview_saved=False
        while time.monotonic() - begin < max_seconds:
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
            if not preview_saved and time.monotonic()-begin>10:
                subprocess.run(['ffmpeg','-nostdin','-v','error','-f','x11grab','-window_id',window,'-draw_mouse','0','-i',os.environ['DISPLAY'],'-frames:v','1','-y',str(dest/'rviz_hud_preview.png')],check=True,timeout=15)
                preview_saved=True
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
        stats = {'scene': scene, 'movie': str(movie), 'goal_reached': goal_event, 'parameters': trial,
                 'recording_begin_steady':begin, 'first_odom': first_odom, 'last_odom': odoms[-1], 'odom_samples': len(odoms),
                 'max_dynamic_tracks': max((s['dynamic'] for s in scene_samples), default=0),
                 'max_static_tracks': max((s['static'] for s in scene_samples), default=0),
                 'max_occlusion_count': max((s['occlusion_count'] for s in scene_samples), default=0),
                 'media': json.loads(probe), 'camera': cfg['Visualization Manager']['Views']['Current']}
        (dest/'recording.json').write_text(json.dumps(stats, indent=2) + '\n')
        (dest/'perception_summary.json').write_text(json.dumps(scene_samples, indent=2) + '\n')
        if not goal_event:
            print('NO GOAL WITHIN VIDEO LIMIT',scene,flush=True)
        if math.hypot(odoms[-1][1] - first_odom[1], odoms[-1][2] - first_odom[2]) < 3:
            print('LIMITED ROBOT MOTION retained',scene,flush=True)
        print('DONE', scene, movie, flush=True)
    finally:
        for process in reversed(processes):
            stop(process)
        for handle in logs:
            handle.close()
        node.destroy_node()
    with (dest/'evaluation.log').open('w') as log:
        subprocess.run(['/usr/bin/python3', str(ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py'),
                        str(dest)], cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenes', nargs='*', choices=['crossing', 'mixed', 'dual', 'occlusion'],
                        default=['crossing', 'mixed', 'dual', 'occlusion'])
    parser.add_argument('--output', type=Path, default=ROOT/'results/50_rviz_videos_20261127')
    parser.add_argument('--domain', type=int, default=229, choices=range(228, 233))
    parser.add_argument('--gazebo-port', type=int, default=11475)
    parser.add_argument('--mpc-root', type=Path, default=ROOT)
    parser.add_argument('--speed-limit', type=float, default=.28)
    parser.add_argument('--lidar-config', type=Path)
    parser.add_argument('--prediction-steps', type=int, default=20)
    parser.add_argument('--max-seconds', type=float, default=180.)
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.mpc_root = args.mpc_root.resolve(strict=True)
    if args.lidar_config is not None:
        args.lidar_config = args.lidar_config.resolve(strict=True)
    if not math.isfinite(args.speed_limit) or not 0 < args.speed_limit <= 1:
        parser.error('speed-limit must be in (0, 1] m/s')
    if not math.isfinite(args.max_seconds) or args.max_seconds <= 0:
        parser.error('max-seconds must be positive')
    if not 1 <= args.prediction_steps <= 100:
        parser.error('prediction-steps must be in 1..100')
    from view_session import allocate
    _, _, locks = allocate(ROOT/'runtime_ros/log/view_sessions', str(args.domain), str(args.gazebo_port))
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY='1',
                      OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    args.output.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_LOG_DIR'] = str(args.output/'recorder_ros')
    rclpy.init()
    try:
        for scene in args.scenes:
            record(scene, args.output, args.gazebo_port, mpc_root=args.mpc_root,
                   speed_limit=args.speed_limit, lidar_config=args.lidar_config,
                   max_seconds=args.max_seconds, prediction_steps=args.prediction_steps)
    finally:
        rclpy.shutdown()
        for lock in locks:
            lock.close()


if __name__ == '__main__':
    main()
