#!/usr/bin/env python3
"""Run one closed-loop Gazebo crossing trial and record the RViz window."""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
import yaml

from prepare_experiment import (GAZEBO, HORIZONS, OPTIMIZATIONS, OUT, OVERLAY, ROOT, ROS, SRC,
                                sha256, trial_profile, write_json)

TOOLS = ROOT/ROS/'tools'
sys.path.insert(0, str(ROOT/'tools/scene_video'))
from view_session import allocate


def stop(process):
    """Give launch and ffmpeg time to close their children/files before escalation."""
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 4), (signal.SIGKILL, 4)):
        if sig == signal.SIGINT and process.poll() is None:
            process.send_signal(sig)
        else:
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                return
        try:
            process.wait(timeout=wait)
        except subprocess.TimeoutExpired:
            continue
        # The launch parent may exit before a child in its process group.
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            return
    if process.poll() is None:
        raise RuntimeError(f'Could not stop process {process.pid}')


def rviz_window(pid, env):
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True, env=env)
    for line in tree.splitlines():
        if 'RViz' not in line:
            continue
        found = re.search(r'0x[0-9a-fA-F]+', line)
        if found:
            window = found.group()
            prop = subprocess.run(['xprop', '-id', window, '_NET_WM_PID'],
                                  capture_output=True, text=True, env=env)
            if re.search(r'=\s*' + str(pid) + r'\s*$', prop.stdout):
                return window
    return None


def probe_movie(movie):
    data = json.loads(subprocess.check_output([
        'ffprobe', '-v', 'error', '-select_streams', 'v:0', '-show_entries',
        'format=duration:stream=codec_name,pix_fmt,width,height,r_frame_rate,nb_frames',
        '-of', 'json', str(movie)], text=True))
    stream = data['streams'][0]
    if stream['codec_name'] != 'h264' or int(stream['nb_frames']) <= 0:
        raise RuntimeError(f'Unexpected RViz video stream: {stream}')
    return data


def preflight_sources(env, config_root):
    output = subprocess.check_output([
        sys.executable, '-c',
        'from sa_srm_mpc_ros import node, lidar_obstacle_bridge; '
        'from integration import evaluation; '
        'print(node.__file__); print(lidar_obstacle_bridge.__file__); print(evaluation.__file__)',
    ], env=env, cwd=config_root, text=True)
    paths = [Path(line).resolve(strict=True) for line in output.splitlines()]
    expected = [SRC/ROS/'node.py', SRC/ROS/'lidar_obstacle_bridge.py', SRC/'integration/evaluation.py']
    if paths != expected:
        raise RuntimeError(f'Unexpected controller/perception/integration sources: {paths}')


def record(args, output, config_root, env, trial):
    dest = output/'crossing'
    dest.mkdir(parents=True)
    movie = output/'videos/crossing_rviz.mp4'
    movie.parent.mkdir()
    trace = dest/'controller.jsonl'
    sim_log = dest/'simulation.log'
    write_json(dest/'trial.json', trial)
    for name in ('config.yaml', 'integration_config.yaml', 'prediction_config.yaml', 'lidar_config.yaml'):
        filename = name if name == 'lidar_config.yaml' else 'mpc_'+name
        (dest/filename).write_bytes((config_root/name).read_bytes())
    (dest/'map.txt').write_bytes((ROOT/GAZEBO/'maps/scene1.txt').read_bytes())
    write_json(dest/'source_sha256.json', {str(p.relative_to(OUT)): sha256(p)
               for p in (*sorted(SRC.rglob('*.py')), *sorted((OVERLAY/'share'/GAZEBO/'launch').glob('*.py')),
                         OVERLAY/'share'/GAZEBO/'gazebo_clock.yaml',
                         Path(__file__), args.world)})
    cfg = yaml.safe_load((ROOT/GAZEBO/'config/lidar_scene_view.rviz').read_text())
    cfg['Panels'] = []
    cfg['Window Geometry'] = {'Width': 1280, 'Height': 960, 'X': 25, 'Y': 40}
    camera = cfg['Visualization Manager']['Views']['Current']
    camera.update({'Distance': 15., 'Pitch': 1.38, 'Yaw': math.pi/2,
                   'Focal Point': {'X': -.7, 'Y': 1.5, 'Z': 0.}})
    config_path = dest/'crossing_recording.rviz'
    config_path.write_text(yaml.safe_dump(cfg, sort_keys=False))

    processes = {}
    odoms = []
    clock = [None]
    goal_event = None
    with ExitStack() as session:
        rclpy.init(args=[])
        session.callback(rclpy.try_shutdown)
        node = rclpy.create_node('horizon_trial_monitor')
        session.callback(node.destroy_node)

        def odom_callback(msg):
            p = msg.pose.pose.position
            odoms.append([msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9, p.x, p.y])

        def clock_callback(msg):
            clock[0] = msg.clock.sec + msg.clock.nanosec*1e-9

        node.create_subscription(Odometry, '/ground_truth/odom', odom_callback, qos_profile_sensor_data)
        node.create_subscription(Clock, '/clock', clock_callback, qos_profile_sensor_data)

        def start(name, cmd):
            log = session.enter_context((dest/f'{name}.log').open('w'))
            process = subprocess.Popen(cmd, cwd=OUT, env=env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            processes[name] = process
            session.callback(stop, process)
            return process

        def spin():
            rclpy.spin_once(node, timeout_sec=.05)
            for name, proc in processes.items():
                if proc.poll() is not None:
                    raise RuntimeError(f'{name} exited with {proc.returncode}. See {dest/f"{name}.log"}')

        def startup(predicate, seconds, name):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                spin()
                result = predicate()
                if result:
                    return result
            raise RuntimeError(f'Timed out waiting for {name}. See logs in {dest}')

        start('visualization', ['ros2', 'launch', GAZEBO, 'lidar_visualization.launch.py',
                                'odom_topic:=/ground_truth/odom', 'rviz:=false', f'prediction_steps:={args.steps}'])
        rviz = start('rviz', ['rviz2', '-d', str(config_path), '--ros-args', '-p', 'use_sim_time:=true'])
        window = startup(lambda: rviz_window(rviz.pid, env), 25, 'the RViz window')
        title = (f'CROSSING | T={trial["horizon_s"]:.1f}s | dt={trial["dt"]:.1f}s | '
                 f'vmax={args.speed_limit:.2f}m/s | q_acc={trial["acceleration_std"]:.2f}')
        filters = ('pad=ceil(iw/2)*2:ceil(ih/2)*2,'
                   'drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:'
                   f"text='{title}':x=20:y=16:fontsize=22:fontcolor=white:box=1:boxcolor=black@0.75")
        encoder = start('ffmpeg', [
            'ffmpeg', '-nostdin', '-hide_banner', '-loglevel', 'warning', '-n',
            '-thread_queue_size', '128', '-f', 'x11grab', '-framerate', '20',
            '-window_id', window, '-draw_mouse', '0', '-i', env['DISPLAY'], '-vf', filters,
            '-an', '-c:v', 'libx264', '-threads', '2', '-preset', 'veryfast', '-crf', '19',
            '-pix_fmt', 'yuv420p', '-r', '20', '-movflags', '+faststart', str(movie)])
        start('recorder', [sys.executable, str(TOOLS/'moving_lidar_record.py'),
                           '--output', str(dest/'recording.jsonl'), '--names', 'r3_a', '--seconds', '900'])
        start('simulation', [
            'ros2', 'launch', GAZEBO, 'wall_dynamic.launch.py', f'world:={args.world}',
            f'solve_budget:={args.solve_budget}', f'stage1_root:={config_root}',
            f'lidar_config:={config_root/"lidar_config.yaml"}', f'speed_limit:={args.speed_limit}',
            'scenario:=crossing', 'dry_run:=false', 'shadow_mode:=false', 'gui:=false',
            f'trace_path:={trace}'])

        startup(lambda: odoms and clock[0] is not None, 45, 'robot self-localization and /clock')

        def sources_confirmed():
            log = sim_log.read_text(errors='replace')
            return all(msg in log for msg in (
                f'Experiment controller source: {SRC/ROS/"node.py"}',
                f'Experiment lidar source: {SRC/ROS/"lidar_obstacle_bridge.py"}'))

        startup(sources_confirmed, 45, 'isolated controller and lidar entry points')
        begin = time.monotonic()
        first_clock = clock[0]
        last_report, offset = begin, 0
        print(f'START crossing N={args.steps}, nominal RTF={trial["rtf"]:.2f}', flush=True)
        while time.monotonic() - begin < args.max_seconds:
            spin()
            if trace.exists():
                with trace.open() as stream:
                    stream.seek(offset)
                    while line := stream.readline():
                        if not line.endswith('\n'):
                            break
                        offset = stream.tell()
                        event = json.loads(line)
                        if event['event'] == 'goal_reached' and goal_event is None:
                            goal_event = event
                            print(f'GOAL crossing at sim {goal_event["ros"]:.3f} s', flush=True)
            if goal_event and clock[0] >= goal_event['ros'] + 6.:
                break
            if time.monotonic() - last_report >= 20.:
                x, y = odoms[-1][1:]
                print(f'RECORDING {time.monotonic()-begin:.0f} wall s, sim {clock[0]:.2f} s, '
                      f'robot pose ({x:.2f}, {y:.2f})', flush=True)
                last_report = time.monotonic()
        wall_seconds = time.monotonic() - begin
        stop(encoder)
        if encoder.returncode not in (0, 255):
            raise RuntimeError(f'ffmpeg returned {encoder.returncode}. See {dest/"ffmpeg.log"}')

    write_json(dest/'recording.json', {
        'goal_reached': goal_event, 'movie': str(movie), 'media': probe_movie(movie), 'camera': camera,
        'first_odom': odoms[0], 'last_odom': odoms[-1], 'odom_samples': len(odoms),
        'wall_seconds': wall_seconds, 'measured_rtf': (clock[0]-first_clock)/wall_seconds,
        'post_goal_sim_seconds': clock[0]-goal_event['ros'] if goal_event else None,
        'verified_sources': [str(SRC/ROS/'node.py'), str(SRC/ROS/'lidar_obstacle_bridge.py')],
    })
    with (dest/'evaluation.log').open('w') as log:
        subprocess.run([sys.executable, str(TOOLS/'evaluate_wall_dynamic.py'), str(dest)],
                       stdout=log, stderr=subprocess.STDOUT, env=env, cwd=OUT, check=True)
    summary = json.loads((dest/'summary.json').read_text())
    goal_distance = summary['last_goal_distance_m']
    goal_tolerance = yaml.safe_load((dest/'mpc_config.yaml').read_text())['simulation']['position_tolerance']
    cylinder_gap = summary['dynamic_gap_estimate_m'].get('r3_a')
    wall_gap = summary['minimum_wall_gap_estimate_m']
    if not goal_event or not summary['goal_reached']:
        raise RuntimeError(f'Goal was not reached within {args.max_seconds} wall seconds. See {dest}')
    if clock[0] < goal_event['ros'] + 6.:
        raise RuntimeError('Recording ended before six post-goal simulation seconds')
    if goal_distance is None or not 0 <= goal_distance <= goal_tolerance:
        raise RuntimeError(f'Final truth pose outside the {goal_tolerance} m tolerance. See {dest/"summary.json"}')
    if not all(isinstance(gap, (int, float)) and math.isfinite(gap) and gap > .02
               for gap in (cylinder_gap, wall_gap)):
        raise RuntimeError(f'Truth clearance must exceed 0.02 m. See {dest/"summary.json"}')
    print(f'DONE {movie}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--steps', type=int, required=True, choices=HORIZONS)
    parser.add_argument('--optimization', choices=OPTIMIZATIONS)
    parser.add_argument('--speed-limit', type=float, default=.28)
    parser.add_argument('--solve-budget', type=float)
    parser.add_argument('--plan-steps', type=int, choices=range(1, 11))
    parser.add_argument('--world', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--max-seconds', type=float)
    parser.add_argument('--domain', type=int)
    parser.add_argument('--gazebo-port', type=int)
    parser.add_argument('--force', action='store_true', help='Archive previous output and run again')
    args = parser.parse_args()
    optimization = OPTIMIZATIONS.get(args.optimization)
    if optimization and args.steps != optimization.steps:
        parser.error('--steps must match the optimization profile')
    profile = optimization.profile if optimization else trial_profile(args.steps)
    dt = optimization.dt if optimization else .1
    if args.solve_budget is None:
        args.solve_budget = profile.solve_budget_s
    if args.world is None:
        args.world = Path('worlds')/profile.world
    if args.max_seconds is None:
        args.max_seconds = profile.max_seconds
    if not (0 < args.speed_limit <= 1 and 0 < args.solve_budget <= 10 and
            math.isfinite(args.max_seconds) and 0 < args.max_seconds < 810):
        parser.error('require speed in (0, 1], solve budget in (0, 10], and wall time in (0, 810)')
    if not os.environ.get('DISPLAY'):
        parser.error('DISPLAY is required for RViz capture')
    runs = OUT/'runs'
    output = (OUT/args.output).resolve()
    if not output.is_relative_to(runs) or output == runs:
        parser.error(f'--output must be a trial directory under {runs}')
    if output.exists() and not args.force:
        parser.error(f'{output} exists. Use --force to archive it before rerunning')
    args.world = (OUT/args.world).resolve(strict=True)
    if not args.world.is_relative_to(OUT):
        parser.error('--world must be inside the experiment directory')
    physics = ET.parse(args.world).find('./world/physics')
    rtf = float(physics.findtext('max_step_size')) * float(physics.findtext('real_time_update_rate'))
    if not 0 < rtf <= 1:
        parser.error('world must specify a nominal RTF in (0, 1]')
    config_dir = optimization.config_dir if optimization else f'horizon_{args.steps}'
    config_root = OUT/'horizon_configs'/config_dir
    integration = yaml.safe_load((config_root/'integration_config.yaml').read_text())
    lidar = yaml.safe_load((config_root/'lidar_config.yaml').read_text())['bridge']
    models = [integration['model']]
    for config_name in ('config.yaml', 'prediction_config.yaml'):
        models.append(yaml.safe_load((config_root/config_name).read_text())['model'])
    if (any(model['dt'] != dt or model['horizon'] != args.steps for model in models) or
            lidar['sample_period'] != dt or lidar['horizon'] != args.steps):
        raise ValueError('Controller, lidar and RViz model horizon/dt must agree')
    if args.plan_steps is None:
        args.plan_steps = int(os.environ.get('CASTOR_EXP_PLAN_STEPS', profile.plan_steps))
    if not 1 <= args.plan_steps <= 10:
        parser.error('plan steps must be in 1..10')

    domain, port, locks = allocate(OUT/'session_locks', args.domain, args.gazebo_port)
    with ExitStack() as session:
        for lock in locks:
            session.enter_context(lock)
        if output.exists():
            if not args.force:
                parser.error(f'{output} was created by another run')
            archived = output.with_name(f'{output.name}.previous-{time.time_ns()}')
            output.rename(archived)
            print(f'Archived {archived}', flush=True)
        output.mkdir(parents=True, exist_ok=False)
        env = dict(os.environ)
        for target, prefix in (('PYTHONPATH', SRC), ('AMENT_PREFIX_PATH', OVERLAY)):
            env[target] = os.pathsep.join(filter(None, (str(prefix), os.environ.get(target))))
        env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1', OPENBLAS_NUM_THREADS='1',
                   OMP_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1',
                   ROS_LOG_DIR=str(output/'ros'), GAZEBO_LOG_PATH=str(output/'gazebo'),
                   GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}', GAZEBO_MODEL_DATABASE_URI='',
                   CASTOR_EXP_GAZEBO_PLUGIN_PATH=str(Path(get_package_prefix(GAZEBO))/'lib'),
                   CASTOR_EXP_PLAN_STEPS=str(args.plan_steps),
                   CASTOR_EXP_RTF=str(rtf))
        # The 10 Hz simulated lidar sends frames about every 0.5 wall seconds
        # at RTF 0.2. Keep the simulation-time prediction deadline separate.
        env.setdefault('CASTOR_EXP_LIDAR_STEADY_AGE', str(max(.3, .16/rtf)))
        os.environ.update({key: env[key] for key in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'ROS_LOG_DIR')})
        trial = dict(scene='scene1', scenario='crossing', mode='motion', spawn=[0., -1.], goal=[0., 4.],
                     yaw=math.pi/2, speed_limit_mps=args.speed_limit, robot_radius_m=.3,
                     mpc_root=str(config_root), dt=dt, horizon=args.steps, horizon_s=round(args.steps*dt, 9),
                     acceleration_std=lidar['acceleration_std'], ros_domain=domain, gazebo_port=port,
                     rtf=rtf, plan_steps=args.plan_steps, solve_budget_s=args.solve_budget,
                     max_observation_age_s=lidar['max_observation_age'], max_wall_seconds=args.max_seconds,
                     lidar_steady_age=float(env['CASTOR_EXP_LIDAR_STEADY_AGE']),
                     state_age=float(env.get('CASTOR_EXP_STATE_AGE', '.1')),
                     position_error=float(env.get('CASTOR_EXP_POS_ERR', '.15')),
                     world=str(args.world), odometry='/ground_truth/odom',
                     odom_velocity_frame='world', obstacle_perception='lidar_scene',
                     optimization=args.optimization,
                     homotopy_multiseed=bool(integration['solver'].get('homotopy_multiseed', False)),
                     scan_impairment=dict(noise_std_m=0., delay_sim_s=0., seed=1))
        preflight_sources(env, config_root)
        record(args, output, config_root, env, trial)


if __name__ == '__main__':
    main()
