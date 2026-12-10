#!/usr/bin/env python3
"""Run one isolated wall trial after sourcing ROS and perception overlays."""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def stop_children(children):
    """Ask each process to shut down once, escalating only if it hangs.

    In particular, signal the ROS launch process itself: launch forwards SIGINT
    to its managed children. Broadcasting SIGINT to the process group as well
    sends those children two interrupts during teardown.
    """
    for child in children:
        if child.poll() is None:
            try:
                child.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
    for sig, timeout in ((signal.SIGTERM, 15.), (signal.SIGKILL, 3.)):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and any(c.poll() is None for c in children):
            time.sleep(.1)
        for child in children:
            if child.poll() is None:
                try:
                    os.killpg(child.pid, sig)
                except ProcessLookupError:
                    pass
    for child in children:
        child.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--scene', choices=('demo_rectangular', 'scene1'), default='demo_rectangular')
    parser.add_argument('--mode', choices=('shadow', 'motion'), default='shadow')
    parser.add_argument('--seconds', type=float, default=45.)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--mpc-root', type=Path, help='independent MPC config/code root; world and sensor assets stay unchanged')
    parser.add_argument('--spawn', nargs=2, type=float)
    parser.add_argument('--goal', nargs=2, type=float)
    parser.add_argument('--yaw', type=float)
    parser.add_argument('--scenario', choices=('crossing','dual','mixed','occlusion'))
    parser.add_argument('--scan-noise-std', type=float, default=0.)
    parser.add_argument('--scan-delay', type=float, default=0.)
    parser.add_argument('--scan-seed', type=int, default=1)
    parser.add_argument('--speed-limit', type=float)
    parser.add_argument('--post-goal-seconds',type=float,default=0.)
    parser.add_argument('--domain', type=int, default=231)
    parser.add_argument('--port', type=int, default=11451)
    args = parser.parse_args()
    if not all(math.isfinite(v) and v >= 0 for v in (args.scan_noise_std, args.scan_delay)):
        parser.error('invalid scan impairment')
    if (args.scan_noise_std or args.scan_delay) and not args.scenario:
        parser.error('scan impairment requires a dynamic scenario')
    if args.scenario and args.scene != 'scene1':parser.error('dynamic scenarios require --scene scene1')
    args.yaw = args.yaw if args.yaw is not None else math.pi/2 if args.scenario else 0.
    speed=args.speed_limit if args.speed_limit is not None else .28 if args.scenario else .2
    if not math.isfinite(speed) or not 0 < speed <= 1. or not math.isfinite(args.post_goal_seconds) or args.post_goal_seconds < 0:
        parser.error('invalid speed limit or post-goal duration')
    if not math.isfinite(args.seconds) or args.seconds <= 0 or not 0 <= args.domain <= 232 or not 1024 <= args.port <= 65535:
        parser.error('invalid duration, ROS domain or Gazebo port')
    root = Path(__file__).resolve().parents[2]
    mpc_root = (args.mpc_root or root).resolve(strict=True)
    for required in ('config.yaml', 'integration_config.yaml', 'mpc/mpc_solver.py'):
        if not (mpc_root / required).is_file():
            parser.error(f'missing MPC root file: {required}')
    package = root / 'sa_srm_mpc_gazebo'
    config = (args.config or package / ('config/lidar_wall_dynamic.yaml' if args.scenario else 'config/lidar_walls.yaml')).resolve(strict=True)
    world = package / f'worlds/{args.scene}.world'
    grid = package / f'maps/{args.scene}.txt'
    spawn = args.spawn or ([0.,-1.] if args.scenario else [-4., -1.] if args.scene == 'demo_rectangular' else [0., 0.])
    goal = args.goal or ([0.,4.] if args.scenario else [-1., -1.] if args.scene == 'demo_rectangular' else [2., 0.])
    names=['_walls']
    if args.scenario:
        from scene1_geometry import models,validate_geometry
        names=list(models(args.scenario));validate_geometry(grid)
    if not all(math.isfinite(v) for v in (*spawn, *goal, args.yaw)):
        parser.error('spawn, goal and yaw must be finite')
    import numpy as np
    from evaluate_wall_smoke import occupied_boxes, segment_box_distance
    rows = np.loadtxt(grid, dtype=int)
    boxes = occupied_boxes(rows)
    for name, point in (('spawn',spawn), ('goal',goal)):
        if (not -rows.shape[1]/2 < point[0] < rows.shape[1]/2 or
                not -rows.shape[0]/2 < point[1] < rows.shape[0]/2 or
                min(segment_box_distance(point,point,box) for box in boxes) < .32):
            parser.error(f'{name} is outside the map or lacks 0.32 m center clearance')
    lock = open(f'/tmp/sa_wall_{args.domain}_{args.port}.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    output = args.output.resolve()
    # A trial directory must be new so raw traces can never be overwritten.
    output.mkdir(parents=True, exist_ok=False)
    (output / 'lidar_config.yaml').write_bytes(config.read_bytes())
    (output / 'map.txt').write_bytes(grid.read_bytes())
    files = [config, world, grid, package / 'launch/wall_smoke.launch.py',
             package / 'launch/r1_isolated.launch.py', Path(__file__),
             root / 'sa_srm_mpc_ros/tools/moving_lidar_record.py']
    if args.scenario:files.extend([package/'launch/wall_dynamic.launch.py',
        root/'sa_srm_mpc_ros/tools/scan_impairment.py', package/'launch/lidar_detection.launch.py',
        root/'sa_srm_mpc_ros/tools/scene1_geometry.py',root/'sa_srm_mpc_ros/tools/scene1_obstacles.py'])
    detector_source = root / 'runtime_ros/src/obstacle_detector/src/obstacle_extractor.cpp'
    if detector_source.is_file(): files.append(detector_source)
    from ament_index_python.packages import get_package_prefix
    detector_prefix = Path(get_package_prefix('obstacle_detector'))
    detector_binary = detector_prefix / 'lib/obstacle_detector/obstacle_extractor_node'
    detector_library = detector_prefix / 'lib/libobstacle_extractor.so'
    metadata = {'scene': args.scene, 'scenario':args.scenario, 'mode': args.mode, 'spawn': spawn, 'goal': goal,
                'yaw': args.yaw, 'seconds_limit_wall': args.seconds, 'speed_limit_mps': speed,
                'post_goal_seconds':args.post_goal_seconds,
                'scan_impairment':{'noise_std_m':args.scan_noise_std,'delay_sim_s':args.scan_delay,'seed':args.scan_seed},
                'solve_budget_s': .15, 'robot_radius_m': .3,
                'ros_domain': args.domain, 'gazebo_port': args.port,
                'mpc_root': str(mpc_root),
                'mpc_config_sha256': {name: hashlib.sha256((mpc_root/name).read_bytes()).hexdigest()
                                      for name in ('config.yaml', 'integration_config.yaml')},
                'detector_prefix': str(detector_prefix),
                'detector_binary_sha256': hashlib.sha256(detector_binary.read_bytes()).hexdigest(),
                'detector_library_sha256': hashlib.sha256(detector_library.read_bytes()).hexdigest(),
                'sha256': {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in files if p.is_relative_to(root)}}
    (output / 'trial.json').write_text(json.dumps(metadata, indent=2) + '\n')
    (output / 'detector_ldd.txt').write_text(subprocess.check_output(['ldd', str(detector_binary)], text=True))
    sources = [root / 'config.yaml', root / 'integration_config.yaml']
    for directory in ('mpc','environment','prediction','risk','integration','sa_srm_mpc_ros/sa_srm_mpc_ros'):
        sources.extend((root / directory).glob('*.py'))
    (output / 'source_sha256.json').write_text(json.dumps({str(p.relative_to(root)):
        hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}, indent=2) + '\n')
    for name in ('config.yaml', 'integration_config.yaml'):
        (output / ('mpc_' + name)).write_bytes((mpc_root/name).read_bytes())
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(args.domain),
               GAZEBO_MASTER_URI=f'http://127.0.0.1:{args.port}',
               ROS_LOG_DIR=str(output / 'ros_logs'), GAZEBO_LOG_PATH=str(output / 'gazebo_logs'),
               OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1',
               PYTHONPATH=f'{root / "sa_srm_mpc_ros"}:{root}:' + os.environ.get('PYTHONPATH', ''))
    dry = 'true' if args.mode == 'shadow' else 'false'
    launch_cmd = ['ros2', 'launch', 'sa_srm_mpc_gazebo', 'wall_dynamic.launch.py' if args.scenario else 'wall_smoke.launch.py',
                  f'stage1_root:={mpc_root}', f'world:={world}', f'lidar_config:={output / "lidar_config.yaml"}',
                  f'spawn_x:={spawn[0]}', f'spawn_y:={spawn[1]}', f'spawn_yaw:={args.yaw}',
                  f'goal_x:={goal[0]}', f'goal_y:={goal[1]}', f'speed_limit:={speed}',
                  f'dry_run:={dry}', f'shadow_mode:={dry}', f'trace_path:={output / "controller.jsonl"}']
    if args.scenario:
        launch_cmd.extend([f'scenario:={args.scenario}',f'scan_noise_std:={args.scan_noise_std}',
            f'scan_delay:={args.scan_delay}',f'scan_seed:={args.scan_seed}'])
    record_cmd = [sys.executable, str(root / 'sa_srm_mpc_ros/tools/moving_lidar_record.py'),
                  '--output', str(output / 'recording.jsonl'), '--names', *names,
                  '--seconds', str(args.seconds + 15.)]
    children, logs = [], []
    outcome = 'shadow_completed' if args.mode == 'shadow' else 'timed_out'
    try:
        for command, filename in ((record_cmd, 'recorder.log'), (launch_cmd, 'launch.log')):
            log = open(output / filename, 'w'); logs.append(log)
            children.append(subprocess.Popen(command, env=env, stdout=log,
                                             stderr=subprocess.STDOUT, start_new_session=True))
        end = time.monotonic() + args.seconds
        goal_received=None
        while time.monotonic() < end:
            if any(child.poll() is not None for child in children):
                outcome = 'process_exited'; break
            trace = output / 'controller.jsonl'
            if trace.exists() and '"event": "goal_reached"' in trace.read_text():
                outcome = 'goal_reached'
                if goal_received is None:goal_received=time.monotonic()
                if time.monotonic()-goal_received >= args.post_goal_seconds:break
            time.sleep(.25)
    finally:
        stop_children(children)
        for log in logs: log.close()
        (output / 'outcome.json').write_text(json.dumps({'outcome': outcome,
            'returncodes': [c.returncode for c in children]}, indent=2) + '\n')
    print(json.dumps({'output': str(output), 'outcome': outcome}), flush=True)
    if outcome == 'process_exited': raise SystemExit(1)


if __name__ == '__main__':
    main()
