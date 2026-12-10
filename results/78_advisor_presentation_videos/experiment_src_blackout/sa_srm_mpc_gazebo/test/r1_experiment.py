"""Bounded isolated Gazebo trial with independent execution-boundary audit."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray, String
from tf2_msgs.msg import TFMessage
from sa_srm_mpc_ros.experiment_process import BoundaryAudit

ROOT = Path(__file__).resolve().parents[2]


def members(group):
    result = []
    for entry in Path('/proc').iterdir():
        if entry.name.isdigit():
            try:
                pid = int(entry.name)
                if os.getpgid(pid) == group and (entry / 'stat').read_text().split()[2] != 'Z':
                    result.append(pid)
            except (OSError, ProcessLookupError):
                pass
    return result


class Guard(Node):
    def __init__(self, out, args):
        super().__init__('r1_boundary_guard')
        self.args = args
        self.events = open(out / 'boundary.jsonl', 'w', buffering=1)
        self.audit = BoundaryAudit()
        self.issue = None
        self.odom = []
        self.distances = []
        self.obstacle_received = {}
        self.commands = []
        self.current_lease = None
        self.twists = []
        self.tf = set()
        self.clock = None
        self.ready_at = None
        self.first_command_at = None
        self.first_clock_sim = None
        self.first_odom_stamp = None
        self.last_clock = self.last_odom = self.last_event = None
        self.max_displacement = self.max_speed = 0.
        self.origin = None
        self.last_speed = float('inf')
        self.last_distance = float('inf')
        self.active_wheels = 0
        self.last_wheel_enabled = False
        self.last_gate_active = False
        self.relay_enabled = True
        self.relay_pub = self.create_publisher(Odometry, '/sa_srm_mpc/test_odom', 10) if args.fault == 'state_loss' else None
        self.zero_targets = 0
        self.owners = set()
        best = QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String, '/sa_srm_mpc/lease_events', self.on_event, best)
        self.create_subscription(Float64MultiArray, '/sa_srm_mpc/leased_cmd', self.on_command, 10)
        self.create_subscription(Twist, '/jackal/cmd_vel', self.on_twist, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        self.create_subscription(Clock, '/clock', self.on_clock, best)
        self.create_subscription(TFMessage, '/tf', self.on_tf, best)
        self.obstacle_subs = [self.create_subscription(PoseStamped, '/sa_srm_mpc/observations/' + name,
            lambda msg, name=name: self.on_obstacle(name, msg), 100)
            for name in args.observation_models.split(',') if name]

    def on_obstacle(self, name, msg):
        if not self.odom:
            return
        now = time.monotonic()
        self.obstacle_received[name] = now
        o = self.odom[-1]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if (msg.header.frame_id != 'world' or not math.isfinite(stamp) or stamp <= 0 or
                not math.isfinite(msg.pose.position.x) or not math.isfinite(msg.pose.position.y)):
            self.issue = 'invalid obstacle truth observation'
            return
        center = math.hypot(msg.pose.position.x-o[3], msg.pose.position.y-o[4])
        self.distances.append((now, stamp, name, msg.pose.position.x, msg.pose.position.y, o[2], o[3], o[4], center))
        if self.args.avoidance_topics and center <= .5:
            self.issue = 'obstacle collision envelope breached'

    def on_clock(self, msg):
        self.last_clock = time.monotonic()
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_tf(self, msg):
        for tf in msg.transforms:
            self.tf.add((tf.header.frame_id, tf.child_frame_id))

    def on_event(self, msg):
        e = json.loads(msg.data)
        self.last_event = time.monotonic()
        e['observer_steady'] = self.last_event
        self.events.write(json.dumps(e) + '\n')
        error = self.audit.observe(e)
        if error:
            self.issue = error
        if e['dry_run'] != self.args.dry_run:
            self.issue = 'unexpected drive mode'
        if e['event'] == 'wheel_apply':
            self.last_wheel_enabled = e['wheel_enabled']
            self.last_gate_active = e['gate_active']
        if e['wheel_enabled']:
            self.active_wheels += 1
            if self.args.avoidance_topics and any(
                    name not in self.obstacle_received or self.last_event-self.obstacle_received[name] > .25
                    for name in self.args.observation_models.split(',') if name):
                self.issue = 'obstacle truth observation unavailable or stale'
            if self.ready_at is None:
                self.issue = 'wheel enabled before startup ready'
            if self.args.dry_run:
                self.issue = 'dry-run enabled wheels'
        if e['zero_joint_targets_issued']:
            self.zero_targets += 1

    def on_command(self, msg):
        values = list(msg.data)
        now = time.monotonic()
        self.commands.append((now, self.clock, *values))
        if self.first_command_at is None:
            self.first_command_at = now
            self.first_clock_sim = self.clock
            self.first_odom_stamp = self.odom[-1][2] if self.odom else None
        if len(values) != 11 or not all(math.isfinite(v) for v in values):
            self.issue = 'invalid leased command'
        elif values[7] < 0 or values[7] > self.args.speed_limit + 1e-8 or abs(values[8]) > 1.5:
            self.issue = 'command outside experiment limits'
        else:
            self.current_lease = (values[7], values[8])
            if self.ready_at is None and (values[7] != 0. or values[8] != 0.):
                self.issue = 'nonzero command before startup ready'

    def on_twist(self, msg):
        self.twists.append((time.monotonic(), self.clock, msg.linear.x, msg.angular.z))
        if msg.linear.x != 0. or msg.angular.z != 0.:
            self.issue = 'nonzero bare Twist'

    def on_odom(self, msg):
        if self.relay_pub is not None and self.relay_enabled:
            self.relay_pub.publish(msg)
        now = time.monotonic()
        self.last_odom = now
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = msg.twist.twist
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        speed = math.hypot(t.linear.x, t.linear.y)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        if self.origin is None:
            self.origin = (p.x, p.y)
        distance = math.hypot(p.x-self.args.goal_x, p.y-self.args.goal_y)
        displacement = math.hypot(p.x-self.origin[0], p.y-self.origin[1])
        self.max_speed = max(self.max_speed, speed)
        self.max_displacement = max(self.max_displacement, displacement)
        self.last_speed, self.last_distance = speed, distance
        self.odom.append((now, self.clock, stamp, p.x, p.y, yaw, t.linear.x,
                          t.linear.y, t.angular.z, speed, distance))
        if not all(math.isfinite(x) for x in (p.x, p.y, yaw, speed, t.angular.z)):
            self.issue = 'nonfinite odometry'
        if speed > self.args.speed_limit + .12 or displacement > self.args.max_displacement:
            self.issue = 'odometry outside experiment envelope'
        if self.args.dry_run and displacement > .02:
            self.issue = 'movement in dry run'


def startup_ready(now, first_command, clock, odom, event, event_source,
                  clock_sim, first_clock_sim, odom_stamp, first_odom_stamp):
    """Require post-command source progress and original freshness limits."""
    return (first_command is not None and all(x is not None for x in
            (clock, odom, event, event_source, clock_sim, first_clock_sim, odom_stamp, first_odom_stamp)) and
            clock > first_command and odom > first_command and event > first_command and event_source > first_command and
            clock_sim > first_clock_sim and odom_stamp > first_odom_stamp and
            0 <= now-clock <= .35 and 0 <= now-odom <= .35 and
            0 <= now-event <= .25 and 0 <= now-event_source <= .25)


def write_csv(path, header, rows):
    with open(path, 'w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def read_trace_batch(path, offset, limit=32):
    """Bound each read so a continuously appended trace cannot starve ROS."""
    records = []
    if not path.exists():
        return offset, records
    with path.open() as stream:
        stream.seek(offset)
        for _ in range(limit):
            pos = stream.tell()
            line = stream.readline()
            if not line or not line.endswith('\n'):
                return pos, records
            records.append(json.loads(line))
        return stream.tell(), records


class TraceReader:
    """Read optional controller diagnostics away from the ROS observation loop."""
    def __init__(self, path, reader=read_trace_batch):
        self.path, self.reader = path, reader
        self.goal = threading.Event()
        self.recovered = threading.Event()
        self.recovered_steady = None
        self.stop = threading.Event()
        self.error = None
        self.max_wall = self.max_cpu = 0.
        self.worst_wall_cpu = self.worst_at = 0.
        self.records = 0
        self.thread = threading.Thread(target=self._run, daemon=True, name='r1-trace-reader')
        self.thread.start()

    def _run(self):
        offset = 0
        try:
            while not self.stop.is_set():
                wall, cpu = time.monotonic(), time.thread_time()
                new_offset, records = self.reader(self.path, offset)
                elapsed, consumed = time.monotonic()-wall, time.thread_time()-cpu
                if elapsed > self.max_wall:
                    self.max_wall, self.worst_wall_cpu = elapsed, consumed
                    self.worst_at = time.monotonic()
                self.max_cpu = max(self.max_cpu, consumed)
                offset = new_offset
                self.records += len(records)
                if any(record.get('event') == 'goal_reached' for record in records):
                    self.goal.set()
                if any(record.get('event') == 'worker_recovery_complete' for record in records):
                    self.recovered_steady = max(record['steady'] for record in records
                                                if record.get('event') == 'worker_recovery_complete')
                    self.recovered.set()
                if not records:
                    self.stop.wait(.01)
        except Exception as exc:
            self.error = repr(exc)

    def close(self):
        self.stop.set()
        self.thread.join(timeout=.1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--dry-min-seconds', type=float, default=8.)
    parser.add_argument('--goal-x', type=float, default=.2)
    parser.add_argument('--goal-y', type=float, default=0.)
    parser.add_argument('--spawn-yaw', type=float, default=0.)
    parser.add_argument('--speed-limit', type=float, default=.12)
    parser.add_argument('--max-displacement', type=float, default=.35)
    parser.add_argument('--min-displacement', type=float, default=.05)
    parser.add_argument('--seconds', type=float, default=60.)
    parser.add_argument('--position-tolerance', type=float, default=.1)
    parser.add_argument('--fault', choices=('state_loss', 'plan_expiry', 'worker_timeout', 'solver_failure', 'prediction_expiry'), default=None)
    parser.add_argument('--stage1-root', default=str(ROOT))
    parser.add_argument('--observation-models', default='')
    parser.add_argument('--avoidance-topics', default='')
    args = parser.parse_args()
    if args.fault == 'solver_failure' and not Path(args.stage1_root).resolve().is_relative_to(Path('/tmp')):
        raise ValueError('solver failure injection requires a temporary test copy')
    if not 0 < args.position_tolerance <= .1:
        raise ValueError('position tolerance must be positive and at most 0.1 m')
    if not math.isfinite(args.dry_min_seconds) or args.dry_min_seconds < 0:
        raise ValueError('invalid dry-run duration')
    domain = os.environ.get('ROS_DOMAIN_ID', '')
    uri = os.environ.get('GAZEBO_MASTER_URI', '')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or domain not in {str(n) for n in range(228, 233)} or not uri.startswith('http://127.0.0.1:'):
        raise ValueError('dedicated local simulation environment required')
    port = int(uri.rsplit(':', 1)[1])
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', port))
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=False)
    trace = out / 'controller.jsonl'
    rclpy.init()
    guard = Guard(out, args)
    for _ in range(15):
        rclpy.spin_once(guard, timeout_sec=.02)
    if guard.count_publishers('/clock') or guard.count_publishers('/sa_srm_mpc/leased_cmd'):
        raise RuntimeError('ROS domain already contains simulation or controller')
    cmd = ['ros2', 'launch', 'sa_srm_mpc_gazebo', 'r1_isolated.launch.py',
           'stage1_root:=' + str(Path(args.stage1_root).resolve()), 'shadow_mode:=false',
           'dry_run:=' + str(args.dry_run).lower(), 'goal_x:=' + str(args.goal_x),
           'goal_y:=' + str(args.goal_y), 'spawn_yaw:=' + str(args.spawn_yaw),
           'speed_limit:=' + str(args.speed_limit), 'trace_path:=' + str(trace)]
    cmd.append('position_tolerance:=' + str(args.position_tolerance))
    if args.observation_models:
        cmd.append('observation_models:=' + args.observation_models)
    if args.avoidance_topics:
        cmd.append('avoidance_topics:=' + args.avoidance_topics)
    if args.fault == 'state_loss':
        cmd.append('odom_topic:=/sa_srm_mpc/test_odom')
    process, issues, success, settled, goal_latched = None, [], False, None, False
    began = time.monotonic()
    trace_reader = None
    remaining = []
    fault_time = fault_pid = fault_stop_time = None
    fault_settled = None
    fault_recovery_time = None
    predictor_resumed = False
    forced_cleanup = False
    last_loop = last_health = began
    last_loop_cpu = time.thread_time()
    worst_loop = worst_spin = worst_trace = 0.
    worst_loop_cpu = 0.
    health = []
    try:
        with open(out / 'launch.log', 'w') as log:
            process = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            trace_reader = TraceReader(trace)
            while time.monotonic()-began < args.seconds:
                before_spin = time.monotonic()
                rclpy.spin_once(guard, timeout_sec=.01)
                now = time.monotonic()
                worst_spin = max(worst_spin, now-before_spin)
                cpu_now = time.thread_time()
                if now-last_loop > worst_loop:
                    worst_loop, worst_loop_cpu = now-last_loop, cpu_now-last_loop_cpu
                last_loop = now
                last_loop_cpu = cpu_now
                if process.poll() is not None:
                    guard.issue = 'launch exited unexpectedly'
                pubs = guard.get_publishers_info_by_topic('/sa_srm_mpc/leased_cmd')
                guard.owners.update(p.node_namespace.rstrip('/') + '/' + p.node_name for p in pubs)
                if len(pubs) > 1 or guard.count_publishers('/jackal/cmd_vel') > 1:
                    guard.issue = 'competing control publisher'
                if guard.first_command_at is not None and guard.first_clock_sim is None and guard.last_clock is not None and guard.last_clock > guard.first_command_at:
                    guard.first_clock_sim = guard.clock
                if guard.first_command_at is not None and guard.first_odom_stamp is None and guard.last_odom is not None and guard.last_odom > guard.first_command_at:
                    guard.first_odom_stamp = guard.odom[-1][2]
                if guard.ready_at is None and startup_ready(now, guard.first_command_at, guard.last_clock,
                        guard.last_odom, guard.last_event, guard.audit.last_steady, guard.clock,
                        guard.first_clock_sim, guard.odom[-1][2] if guard.odom else None, guard.first_odom_stamp):
                    guard.ready_at = now
                if guard.ready_at is None:
                    if now-began > 12:
                        guard.issue = 'startup readiness timeout'
                else:
                    if guard.last_clock is not None and now-guard.last_clock > .35:
                        guard.issue = 'clock lost'
                    if guard.last_odom is not None and now-guard.last_odom > .35:
                        guard.issue = 'odometry lost'
                    if guard.last_event is not None and now-guard.last_event > .25:
                        guard.issue = 'boundary observation timeout'
                    if guard.audit.last_steady is not None and now-guard.audit.last_steady > .25:
                        guard.issue = 'boundary event source timeout'
                if trace_reader.error is not None:
                    guard.issue = 'controller trace reader failed: ' + trace_reader.error
                if now-last_health >= 1. or guard.issue:
                    health.append(dict(steady=now, ros=guard.clock,
                                       clock_age=now-guard.last_clock if guard.last_clock else None,
                                       odom_age=now-guard.last_odom if guard.last_odom else None,
                                       boundary_age=now-guard.last_event if guard.last_event else None,
                                       event_seq=guard.audit.last_seq, event_steady=guard.audit.last_steady,
                                       loop_max_s=worst_loop, spin_max_s=worst_spin, trace_max_s=worst_trace,
                                       loop_worst_cpu_s=worst_loop_cpu,
                                       reader_wall_max_s=trace_reader.max_wall, reader_cpu_max_s=trace_reader.max_cpu,
                                       reader_worst_wall_cpu_s=trace_reader.worst_wall_cpu,
                                       reader_worst_at=trace_reader.worst_at,
                                       reader_records=trace_reader.records,
                                       ready=guard.ready_at is not None, issue=guard.issue))
                    last_health = now
                goal_latched = trace_reader.goal.is_set()
                fault_motion = (guard.last_speed > .08 and guard.active_wheels > 10) or (args.dry_run and
                    guard.current_lease is not None and guard.current_lease[0] > .02)
                if args.fault and fault_time is None and fault_motion:
                    # Locate only the controller inside the test's own launch process group.
                    candidates = []
                    for pid in members(process.pid):
                        try:
                            cmdline = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
                            if 'lib/sa_srm_mpc_ros/safe_mpc_controller' in cmdline:
                                candidates.append(pid)
                        except OSError:
                            pass
                    if len(candidates) != 1:
                        guard.issue = 'cannot uniquely identify test controller for fault injection'
                    elif args.fault == 'state_loss':
                        guard.relay_enabled = False
                    elif args.fault == 'solver_failure':
                        (Path(args.stage1_root)/'inject_solver_failure').touch(exist_ok=False)
                    elif args.fault == 'prediction_expiry':
                        predictors = []
                        for pid in members(process.pid):
                            try:
                                line = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode(errors='replace')
                                if 'lib/sa_srm_mpc_ros/obstacle_prediction' in line:
                                    predictors.append(pid)
                            except OSError:
                                pass
                        if len(predictors) != 1:
                            guard.issue = 'cannot uniquely identify prediction process for fault injection'
                        else:
                            fault_pid = predictors[0]
                            os.kill(fault_pid, signal.SIGSTOP)
                    else:
                        fault_pid = candidates[0]
                        if args.fault == 'worker_timeout':
                            children = [pid for task in Path(f'/proc/{fault_pid}/task').iterdir()
                                        for pid in (task/'children').read_text().split()]
                            # multiprocessing also has a resource tracker; select the spawn worker.
                            workers = [int(pid) for pid in children if 'spawn_main' in Path(f'/proc/{pid}/cmdline').read_bytes().decode(errors='replace')]
                            if len(workers) != 1:
                                guard.issue = 'cannot uniquely identify solver worker for fault injection'
                            else:
                                fault_pid = workers[0]
                        if not guard.issue:
                            os.kill(fault_pid, signal.SIGSTOP)
                    if not guard.issue:
                        fault_time = time.monotonic()
                if guard.issue:
                    issues.append(guard.issue)
                    break
                if args.fault and fault_time is not None:
                    zero_command = (not guard.last_gate_active if args.fault == 'plan_expiry' else guard.current_lease == (0., 0.))
                    stopped = guard.last_speed <= .05 and not guard.last_wheel_enabled and zero_command
                    if stopped:
                        if fault_stop_time is None:
                            fault_stop_time = now
                        fault_settled = fault_settled or now
                    elif fault_settled is not None and now-fault_settled < 1.:
                        issues.append('motion or nonzero command before one-second stop')
                        break
                    if args.fault == 'prediction_expiry' and fault_settled is not None and now-fault_settled >= 1. and not predictor_resumed:
                        os.kill(fault_pid, signal.SIGCONT)
                        predictor_resumed = True
                    if args.fault in ('worker_timeout', 'solver_failure', 'prediction_expiry'):
                        if (trace_reader.recovered_steady is not None and
                                trace_reader.recovered_steady >= fault_time and fault_recovery_time is None):
                            fault_recovery_time = now
                        resumed = (guard.current_lease is not None and guard.current_lease[0] > .01 and
                                   (args.dry_run or guard.last_wheel_enabled))
                        if fault_recovery_time is not None and resumed:
                            success = (fault_settled is not None and fault_settled - fault_time <= 1. and
                                       fault_recovery_time - fault_settled >= 1.)
                            if not success: issues.append('invalid fault stop or recovery timing')
                            break
                    elif fault_settled is not None and now - fault_settled >= 1.:
                        success = fault_settled - fault_time <= 1.
                        if not success: issues.append('fault stop exceeded 1 second')
                        break
                    if now - fault_time > 8.:
                        issues.append('fault recovery or stable stop timed out')
                        break
                if guard.issue:
                    issues.append(guard.issue)
                    break
                if args.dry_run and not args.fault:
                    nonzero = sum(abs(c[9]) > 1e-10 or abs(c[10]) > 1e-10 for c in guard.commands if len(c) == 13)
                    if nonzero >= 8 and guard.zero_targets > 50 and now-began > args.dry_min_seconds:
                        success = True
                        break
                elif not args.fault and (goal_latched and guard.current_lease == (0., 0.) and
                      guard.max_displacement >= args.min_displacement and
                      guard.last_distance <= args.position_tolerance and guard.last_speed <= .05):
                    settled = settled or now
                    if now-settled >= 1.:
                        success = True
                        break
                else:
                    settled = None
    finally:
        if process is not None:
            try:
                if issues:
                    # An unsafe observation must still stop the entire experiment immediately.
                    os.killpg(process.pid, signal.SIGKILL)
                else:
                    # Let ROS launch deliver one orderly shutdown to its children.
                    # Signalling the whole group also signals launch's children directly,
                    # so launch may then send them a second, competing shutdown signal.
                    process.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=1 if issues else 6)
            except subprocess.TimeoutExpired:
                pass
            until = time.monotonic()+1
            while members(process.pid) and time.monotonic() < until:
                time.sleep(.05)
            remaining = members(process.pid)
            if remaining:
                forced_cleanup = True
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                until = time.monotonic()+3
                while members(process.pid) and time.monotonic() < until:
                    time.sleep(.05)
                remaining = members(process.pid)
        if trace_reader is not None:
            trace_reader.close()
        write_csv(out/'odom.csv', ['steady','ros','stamp','x','y','yaw','vx','vy','omega','speed','distance'], guard.odom)
        write_csv(out/'commands.csv', ['received','ros','session','epoch','goal','plan','seq','stamp','expiry','v','omega','emitted_ros','published_steady'], guard.commands)
        write_csv(out/'twist.csv', ['received','ros','v','omega'], guard.twists)
        write_csv(out/'obstacle_distances.csv', ['steady','obstacle_stamp','id','obstacle_x','obstacle_y',
                  'robot_stamp','robot_x','robot_y','center_distance'], guard.distances)
        summary = dict(success=success and not issues and not remaining, issues=issues,
                       goal_latched=goal_latched, ready_at=guard.ready_at, max_displacement=guard.max_displacement,
                       max_speed=guard.max_speed, last_distance=guard.last_distance,
                       last_speed=guard.last_speed, odom_count=len(guard.odom),
                       command_count=len(guard.commands), active_wheels=guard.active_wheels,
                       zero_targets=guard.zero_targets, owners=sorted(guard.owners),
                       fault=args.fault, fault_time=fault_time, fault_pid=fault_pid, fault_stop_time=fault_stop_time,
                       min_obstacle_center_distance=min((d[-1] for d in guard.distances), default=None),
                       fault_recovery_time=fault_recovery_time,
                       tf=sorted(guard.tf), forced_cleanup=forced_cleanup, remaining=remaining)
        (out/'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        (out/'observer_health.json').write_text(json.dumps(health, indent=2) + '\n')
        print(json.dumps(summary), flush=True)
        guard.events.close()
        guard.destroy_node()
        rclpy.shutdown()
    if not summary['success']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
