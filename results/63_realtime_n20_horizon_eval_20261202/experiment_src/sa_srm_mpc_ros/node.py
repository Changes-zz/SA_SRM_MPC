"""Single ROS adapter/supervisor: only this node publishes final commands."""
import hashlib
from dataclasses import replace
from functools import wraps
import json
import math
import os
import sys
from pathlib import Path
import time
from urllib.parse import urlparse

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import Float64MultiArray, String, Bool
from visualization_msgs.msg import Marker
import yaml
from numpy.linalg import LinAlgError

from .core import velocity_in_fixed_frame, OdomBuffer, StateAdapter, Supervisor, WorkerRecovery, goal_reached, prediction_solve_budget
from .worker import SolverWorker, stage4_solve
from .trace import Trace
from .lease_protocol import ShadowLeaseEncoder
from .deployment import require_deployment
from .cost_markers import cost_marker


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def timed_callback(function):
    """Record callback wall time through the existing asynchronous trace."""
    @wraps(function)
    def measured(self, *args, **kwargs):
        started = time.monotonic()
        try:
            return function(self, *args, **kwargs)
        finally:
            finished = time.monotonic()
            self.trace.emit('callback_timing', callback=function.__name__,
                            steady=started, elapsed=finished-started)
    return measured


def request_due(stamp, last_stamp, model_dt):
    """Use each new state at most once; a solve must finish before another starts."""
    return last_stamp is None or stamp > last_stamp + 1e-9


def require_isolated_simulation(shadow, sim_time, environ):
    if not isinstance(shadow, bool):
        raise ValueError('shadow_mode must be boolean')
    if not shadow:
        uri = urlparse(environ.get('GAZEBO_MASTER_URI', ''))
        domain = environ.get('ROS_DOMAIN_ID', '')
        if (not sim_time or environ.get('ROS_LOCALHOST_ONLY') != '1' or
                domain not in {str(n) for n in range(228, 233)} or
                uri.scheme != 'http' or uri.hostname not in ('127.0.0.1', 'localhost')):
            raise ValueError('motion requires isolated local Gazebo and simulation time')


class SafeMPC(Node):
    def __init__(self):
        super().__init__('safe_mpc_controller')
        self.declare_parameter('stage1_root', '')
        self.declare_parameter('goal_x', 5.0)
        self.declare_parameter('goal_y', 3.0)
        self.declare_parameter('odom_topic', '/ground_truth/odom')
        self.declare_parameter('fixed_frame', 'world')
        self.declare_parameter('frame', '')  # Legacy alias.
        self.declare_parameter('deployment', 'sim')
        self.declare_parameter('operator_confirmed', False)
        self.declare_parameter('estop_available', False)
        self.declare_parameter('estop_topic', '/emergency_stop')
        self.declare_parameter('cmd_topic', '/jackal/cmd_vel')
        self.declare_parameter('lease_topic', '/sa_srm_mpc/leased_cmd')
        self.declare_parameter('drive_event_topic', '/sa_srm_mpc/lease_events')
        self.declare_parameter('child_frame', 'base_link')
        self.declare_parameter('odom_velocity_frame', 'difference')
        self.declare_parameter('trace_path', '')
        self.declare_parameter('shadow_mode', True)
        self.declare_parameter('command_speed_limit', 1.0)
        self.declare_parameter('solve_budget', 0.1)
        self.declare_parameter('position_tolerance', -1.0)
        self.declare_parameter('avoidance_topics', '')
        self.declare_parameter('perception_mode', 'truth')
        self.declare_parameter('scene_topic', '/sa_srm_mpc/perception/scene')
        self.declare_parameter('lidar_acceleration_std', .4)
        self.declare_parameter('occluded_speed_limit', .25)
        self.declare_parameter('occlusion_hold_seconds', .5)
        root = Path(self.get_parameter('stage1_root').value).resolve()
        if not (root / 'mpc' / 'mpc_solver.py').is_file():
            raise ValueError('stage1_root must point to the original project root')
        config_file = root / 'config.yaml'
        config_bytes = config_file.read_bytes()
        config = yaml.safe_load(config_bytes)
        model, limits = config['model'], config['limits']
        if model['dt'] not in (.1, .15, .2):
            raise ValueError('Experiment expects model dt=0.1, 0.15 or 0.2')
        config_digest = hashlib.sha256(config_bytes).hexdigest()
        self.get_logger().info('Stage 1 root: %s; config SHA-256: %s' % (root, config_digest))
        speed_cap = float(self.get_parameter('command_speed_limit').value)
        if not math.isfinite(speed_cap) or not limits['speed'][0] < speed_cap <= limits['speed'][1]:
            raise ValueError('command_speed_limit must be within Stage 1 speed bounds')
        self.get_logger().info(f'Experiment controller source: {Path(__file__).resolve()}')
        # Time-scale pacing for the isolated simulator. Optional offsets keep
        # the production state-age (sim s) and position-error (m) by default.
        self.experiment_rtf = float(os.environ.get('CASTOR_EXP_RTF', '1.0'))
        self.lidar_steady_age = float(os.environ.get('CASTOR_EXP_LIDAR_STEADY_AGE', '0.3'))
        state_age = float(os.environ.get('CASTOR_EXP_STATE_AGE', '0.1'))
        position_error = float(os.environ.get('CASTOR_EXP_POS_ERR', '0.15'))
        if not all(math.isfinite(v) and v > 0 for v in (
                self.experiment_rtf, self.lidar_steady_age, state_age, position_error)):
            raise ValueError('invalid experimental RTF or age/position limits')
        plan_steps = int(os.environ.get('CASTOR_EXP_PLAN_STEPS', '3'))
        solve_budget = float(self.get_parameter('solve_budget').value)
        if not math.isfinite(solve_budget) or not 0 < solve_budget <= 10.:
            raise ValueError('solve_budget must be in (0, 10] seconds')
        self.supervisor = Supervisor(dt=float(model['dt']), speed=(limits['speed'][0], speed_cap),
                                     acceleration=tuple(limits['acceleration']), yaw_rate=tuple(limits['yaw_rate']),
                                     speed_error=max(.3, speed_cap + .05),
                                     expiry_margin=0., command_step=.05, plan_steps=plan_steps,
                                     solve_budget=solve_budget, state_age=state_age,
                                     position_error=position_error)
        self.odom_buffer = OdomBuffer()
        self.fixed_frame = self.get_parameter('frame').value or self.get_parameter('fixed_frame').value
        if not self.fixed_frame or self.fixed_frame.startswith('/'):
            raise ValueError('invalid fixed_frame')
        self.adapter = StateAdapter(self.fixed_frame, self.get_parameter('child_frame').value,
                                    limits['speed'][1])
        self.odom_velocity_frame = self.get_parameter('odom_velocity_frame').value
        if self.odom_velocity_frame not in ('world', 'child', 'difference'):
            raise ValueError('odom_velocity_frame must be world, child or difference')
        self.goal = (float(self.get_parameter('goal_x').value), float(self.get_parameter('goal_y').value))
        self.position_tolerance = float(config['simulation']['position_tolerance'])
        requested_tolerance = float(self.get_parameter('position_tolerance').value)
        if requested_tolerance != -1.0:
            if not math.isfinite(requested_tolerance) or not 0 < requested_tolerance <= self.position_tolerance:
                raise ValueError('position_tolerance must be positive and no larger than Stage 1 tolerance')
            self.position_tolerance = requested_tolerance
        self.speed_tolerance = float(config['simulation']['speed_tolerance'])
        self.goal_latched = False
        if not all(math.isfinite(x) for x in self.goal):
            raise ValueError('goal must be finite')
        self.shadow_mode = self.get_parameter('shadow_mode').value
        self.deployment = self.get_parameter('deployment').value
        require_deployment(self.deployment, self.shadow_mode, self.get_parameter('use_sim_time').value,
                           speed_cap, self.get_parameter('operator_confirmed').value,
                           self.get_parameter('estop_available').value, os.environ)
        self.estop_received = None
        self.estop_active = True
        if self.deployment == 'real':
            self.create_subscription(Bool, self.get_parameter('estop_topic').value, self.on_estop, 1)
        self.trace = Trace(self.get_parameter('trace_path').value)
        topics = [x.strip() for x in self.get_parameter('avoidance_topics').value.split(',') if x.strip()]
        if len(topics) != len(set(topics)) or any(not x.startswith('/') for x in topics):
            raise ValueError('avoidance_topics must be unique absolute topic names')
        self.avoidance_topics = tuple(topics)
        self.perception_mode = self.get_parameter('perception_mode').value
        if self.perception_mode not in ('truth', 'lidar_scene') or (self.perception_mode == 'lidar_scene' and topics):
            raise ValueError('invalid perception mode or conflicting truth topics')
        if self.deployment == 'real' and self.perception_mode != 'lidar_scene':
            raise ValueError('real deployment requires lidar_scene perception')
        self.scene_topic = self.get_parameter('scene_topic').value
        self.lidar_acceleration_std = float(self.get_parameter('lidar_acceleration_std').value)
        if not self.scene_topic.startswith('/') or not math.isfinite(self.lidar_acceleration_std) or self.lidar_acceleration_std < 0:
            raise ValueError('invalid lidar topic or acceleration std')
        self.lidar_scene = None
        if self.perception_mode == 'lidar_scene':
            sys.path.insert(0, str(root))
            from .lidar_scene import OcclusionSpeedPolicy
            self.occlusion_policy = OcclusionSpeedPolicy(speed_cap, float(self.get_parameter('occluded_speed_limit').value),
                                                         float(self.get_parameter('occlusion_hold_seconds').value))
        self.r3_obstacles = {}
        self.integration_digest = hashlib.sha256((root/'integration_config.yaml').read_bytes()).hexdigest() if SafeMPC._srm_enabled(self) else ''
        self.first_step_slack_limit = (float(yaml.safe_load((root/'integration_config.yaml').read_text())
                                             ['safety']['first_step_slack_limit']) if SafeMPC._srm_enabled(self) else None)
        self.r3_config = None
        if SafeMPC._srm_enabled(self):
            sys.path.insert(0, str(root))
            from integration.settings import load_config
            self.r3_config = load_config(root/'integration_config.yaml')
            # Import Stage 4 recheck dependencies before timers/subscriptions
            # start; the first SciPy import must not stall a live callback.
            from . import srm_shadow  # noqa: F401
        if SafeMPC._srm_enabled(self):
            self.worker = SolverWorker(str(root), timeout=solve_budget + .25,
                                       solver=stage4_solve, config_digest=config_digest,
                                       integration_digest=self.integration_digest)
            try:
                self.worker.wait_ready()
            except Exception:
                self.worker.close()
                raise
        else:
            self.worker = SolverWorker(str(root), config_digest=config_digest)
        self.recovery = WorkerRecovery()
        self.planar_speed = None
        self.planar_speed_stamp = None
        self.create_subscription(String, self.get_parameter('drive_event_topic').value, self.on_drive_event,
            QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.publisher = self.create_publisher(Twist, self.get_parameter('cmd_topic').value, 10)
        self.plan_publisher = self.create_publisher(RosPath, '/sa_srm_mpc/predicted_path', 10)
        self.risk_publisher = self.create_publisher(Marker, '/sa_srm_mpc/risk_marker', 10)
        self.goal_subscription = self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.lease_publisher = self.create_publisher(Float64MultiArray, self.get_parameter('lease_topic').value, 1)
        self.shadow_input = self.create_publisher(String, '/sa_srm_mpc/shadow_input', 10)
        self.lease_encoder = ShadowLeaseEncoder()
        self.lease_armed = False
        self.subscription = self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)
        self.r3_subscriptions = [self.create_subscription(String, topic,
            lambda msg, topic=topic: self.on_obstacle(topic, msg), 10) for topic in topics]
        if self.perception_mode == 'lidar_scene':
            self.create_subscription(String, self.scene_topic, self.on_scene, 10)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.on_tick, clock=self.steady_clock)
        self.result_timer = self.create_timer(0.01, self.on_result, clock=self.steady_clock)
        self.last_request_stamp = None
        self.request_in_flight = False
        self.last_epoch = self.supervisor.epoch
        self.last_reason = None
        self._last_solve_elapsed = 0.0
        self._plan_verified = False
        self._verified_obstacles = None
        self._verified_until = None
        self._verified_steady_until = None
        self._ownership_ok = False
        self._ownership_next = 0.
        SafeMPC._command_ownership_ok(self, time.monotonic())
        self.add_on_set_parameters_callback(self.on_parameters)

    def on_parameters(self, parameters):
        fixed = {'fixed_frame', 'deployment', 'operator_confirmed', 'estop_available', 'estop_topic', 'cmd_topic', 'lease_topic', 'drive_event_topic', 'stage1_root', 'goal_x', 'goal_y', 'odom_topic', 'frame', 'child_frame', 'odom_velocity_frame', 'use_sim_time', 'trace_path', 'shadow_mode', 'command_speed_limit', 'position_tolerance', 'avoidance_topics', 'solve_budget', 'perception_mode', 'scene_topic', 'lidar_acceleration_std', 'occluded_speed_limit', 'occlusion_hold_seconds'}
        if any(param.name in fixed for param in parameters):
            return SetParametersResult(successful=False, reason='R0 parameters are fixed at startup')
        return SetParametersResult(successful=True)

    def on_estop(self, msg):
        self.estop_active, self.estop_received = bool(msg.data), time.monotonic()
        if self.estop_active:
            self.supervisor.invalidate('emergency stop')
            self._publish_command(self.get_clock().now().nanoseconds*1e-9)

    def _fixed_frame(self):
        return getattr(getattr(self, 'adapter', None), 'frame', 'world')

    def _command_ownership_ok(self, steady):
        # Cache DDS graph queries for one second, while continuing deadline and
        # state checks on every tick. A competing publisher is latched unsafe.
        if getattr(self, 'deployment', 'sim') == 'sim' or steady >= getattr(self, '_ownership_next', 0.):
            param = lambda name, default: self.get_parameter(name).value if hasattr(self, 'get_parameter') else default
            topics = (param('cmd_topic', '/jackal/cmd_vel'), param('lease_topic', '/sa_srm_mpc/leased_cmd'))
            ok = all(self.count_publishers(t) <= 1 for t in topics)
            self._ownership_ok = ok and (getattr(self, 'deployment', 'sim') == 'sim' or not getattr(self, '_ownership_fault', False))
            self._ownership_fault = not self._ownership_ok
            self._feedback_owner_ok = self.count_publishers(param('drive_event_topic', '/sa_srm_mpc/lease_events')) == 1
            self._ownership_next = steady+1.
        return self._ownership_ok

    def _srm_enabled(self):
        return getattr(self, 'perception_mode', 'truth') == 'lidar_scene' or bool(getattr(self, 'avoidance_topics', ()))

    @timed_callback
    def on_scene(self, msg):
        from .lidar_scene import validate_scene
        steady = time.monotonic()
        ros = self.get_clock().now().nanoseconds*1e-9
        try:
            value = json.loads(msg.data)
            incoming, static, _, visible = validate_scene(value, self.lidar_acceleration_std, SafeMPC._fixed_frame(self))
            if self.lidar_scene is not None and value['stamp'] <= self.lidar_scene[0]['stamp']:
                raise ValueError('out-of-order scene')
            self.lidar_scene = (value, steady)
            previous = self.supervisor.speed[1]
            limit = SafeMPC._update_lidar_speed_limit(self, visible, ros, steady)
            SafeMPC._mark_plan_dirty(self)
            plan = self.supervisor.plan
            changed = (plan is not None and
                       not {o['id'] for o in incoming}.issubset({o['id'] for o in plan.request.obstacles}))
            if plan is not None and (changed or (limit < previous and getattr(self, 'deployment', 'sim') == 'sim')):
                self.supervisor.invalidate('occlusion speed limit' if limit < previous else 'scene changed', True)
                self.supervisor.stop_command(ros); self._publish_command(ros)
            elif plan is not None and static != plan.request.static_obstacles:
                if not SafeMPC._static_plan_safe(self, plan, static, ros, steady):
                    self.supervisor.invalidate('unsafe static scene', True)
                    self.supervisor.stop_command(ros); self._publish_command(ros)
                    self.trace.emit('scene_changed_stop', ros=ros, steady=steady, reason='unsafe static scene')
                elif getattr(self.supervisor, 'plan_retained', False) and not SafeMPC._ensure_retained_plan_safe(self, ros, steady):
                    SafeMPC._stop_for_retained_recheck(self, ros, steady)
            elif plan is not None and getattr(self.supervisor, 'plan_retained', False) and not SafeMPC._ensure_retained_plan_safe(self, ros, steady):
                SafeMPC._stop_for_retained_recheck(self, ros, steady)
        except (KeyError, ValueError, TypeError, ArithmeticError, LinAlgError):
            self.lidar_scene = None
            SafeMPC._stop_for_prediction_fault(self, ros, steady, 'lidar scene invalid')

    def _update_lidar_speed_limit(self, visible, ros, steady):
        previous = self.supervisor.speed[1]
        target = self.occlusion_policy.update(visible, steady)
        limit = SafeMPC._reachable_lidar_limit(self, target)
        self.supervisor.speed = (self.supervisor.speed[0], limit)
        if abs(limit-previous) > 1e-9:
            value = self.lidar_scene[0] if self.lidar_scene is not None else {}
            diagnostics = value.get('diagnostics', {})
            self.trace.emit('lidar_speed_limit', ros=ros, steady=steady,
                            visible=visible, target_limit=target, applied_limit=limit,
                            coasting_count=diagnostics.get('coasting_count',0),
                            lost_count=value.get('occlusion_count',0),
                            static_capacity_omitted=diagnostics.get('static_capacity_omitted',0))
        return limit

    def _scene_for_state(self, stamp, ros, steady):
        from .lidar_scene import scene_for_state
        if self.lidar_scene is None: raise ValueError('scene unavailable')
        value, received = self.lidar_scene
        return scene_for_state(value, received, stamp, ros, steady, self.lidar_acceleration_std,
                               SafeMPC._fixed_frame(self), steady_age=self.lidar_steady_age)

    def _reachable_lidar_limit(self, target):
        from .lidar_scene import reachable_speed_limit
        state = getattr(self.supervisor, 'state', None)
        if state is None:
            return target
        return reachable_speed_limit(target, self.occlusion_policy.base_limit, state.v,
                                     self.supervisor.acceleration[0], self.supervisor.dt)

    def _static_plan_safe(self, plan, static, ros, steady, *, new_plan=False):
        from .srm_shadow import static_remaining_plan_safe, static_new_plan_safe
        sup = self.supervisor
        if not sup.fresh(ros, steady):
            return False
        try:
            check = static_new_plan_safe if new_plan else static_remaining_plan_safe
            return check(plan, sup.state, ros, sup.plan_end(plan), static, self.r3_config)
        except (ValueError, TypeError, KeyError, AttributeError, ArithmeticError, LinAlgError):
            return False

    def _lidar_stream_healthy(self, ros, steady):
        from .lidar_scene import validate_scene
        try:
            value, received = self.lidar_scene
            _, _, deadline, _ = validate_scene(value, self.lidar_acceleration_std, SafeMPC._fixed_frame(self))
            return 0 <= steady-received < self.lidar_steady_age and value['stamp'] <= ros+.05 and ros < deadline
        except (KeyError, ValueError, TypeError, ArithmeticError, LinAlgError):
            return False

    def _mark_plan_dirty(self):
        self._plan_verified = False
        self._verified_obstacles = None
        self._verified_until = None
        self._verified_steady_until = None

    def on_goal(self, message):
        """Change goals atomically; an outstanding old-goal solve is revoked."""
        point = message.pose.position
        if message.header.frame_id != self.adapter.frame or not all(math.isfinite(x) for x in (point.x, point.y)):
            self.get_logger().warning('Ignoring goal: expected finite coordinates in ' + self.adapter.frame)
            return
        self.goal = (float(point.x), float(point.y))
        self.goal_latched = False
        self.supervisor.goal_revision += 1
        self.supervisor.invalidate('goal changed')
        SafeMPC._mark_plan_dirty(self)
        ros = self.get_clock().now().nanoseconds * 1e-9
        self.supervisor.stop_command(ros)
        self._publish_command(ros)
        self.last_request_stamp = None
        self.trace.emit('goal_changed', ros=ros, goal=self.goal, goal_revision=self.supervisor.goal_revision)

    def _publish_predicted_path(self, result):
        path = RosPath()
        path.header.frame_id = self.adapter.frame
        path.header.stamp = self.get_clock().now().to_msg()
        for row in result.predicted:
            if len(row) < 2 or not all(math.isfinite(float(v)) for v in row):
                return
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(row[0]), float(row[1])
            # Visualization only: keep the 2-D plan above the static-map floor
            # (top z=0.03) so its future portion is visible in RViz.
            pose.pose.position.z = .18
            pose.pose.orientation.w = 1.
            path.poses.append(pose)
        self.plan_publisher.publish(path)
        if result.predicted:
            self.risk_publisher.publish(cost_marker(path.header, result.predicted[0], result.costs))

    def _stop_for_prediction_fault(self, ros, steady, reason=None):
        SafeMPC._mark_plan_dirty(self)
        self.supervisor.invalidate(reason or 'prediction fault', True)
        if not self.recovery.active:
            self.recovery.trigger()
        self.supervisor.stop_command(ros)
        self._publish_command(ros)
        kwargs = {'reason': reason} if reason is not None else {}
        self.trace.emit('prediction_recovery_started', ros=ros, steady=steady, **kwargs)

    def _stop_for_retained_recheck(self, ros, steady):
        """Stop an unverified old plan without revoking an in-flight replacement."""
        try:
            import numpy as np
            from risk.monte_carlo import validate_prediction
            if getattr(self, 'perception_mode', 'truth') == 'lidar_scene' and not SafeMPC._lidar_stream_healthy(self, ros, steady):
                raise ValueError('lidar scene stale')
            for topic in getattr(self, 'avoidance_topics', ()):
                item, received = self.r3_obstacles[topic]
                stamp, until = float(item['stamp']), float(item['valid_until'])
                if (item.get('valid') is not True or item.get('frame') != SafeMPC._fixed_frame(self) or
                        item.get('stamp_basis') != 'gazebo_world_update' or
                        not all(math.isfinite(x) for x in (stamp, until, received)) or
                        not 0 <= steady-received < .3 or stamp > ros + .05 or ros >= until):
                    raise ValueError('prediction stream invalid or stale')
                mean = np.asarray(item['mean'], dtype=float).reshape(1, 4)
                cov = np.asarray(item['covariance'], dtype=float).reshape(1, 4, 4)
                validate_prediction({'mean_states': mean, 'cov_states': cov})
        except (KeyError, TypeError, ValueError, ArithmeticError, LinAlgError):
            SafeMPC._stop_for_prediction_fault(self, ros, steady, 'prediction stream invalid or stale')
            return
        SafeMPC._mark_plan_dirty(self)
        self.supervisor.invalidate('retained plan recheck failed')
        self.supervisor.stop_command(ros)
        self._publish_command(ros)
        self.trace.emit('retained_plan_stop', ros=ros, steady=steady,
                        reason='retained plan recheck failed')

    def _ensure_retained_plan_safe(self, ros=None, steady=None):
        """Return True when the retained plan was already verified for the current inputs."""
        if getattr(self, '_plan_verified', False):
            until = getattr(self, '_verified_until', None)
            steady_until = getattr(self, '_verified_steady_until', None)
            if ((until is None or ros is None or ros + .1 <= until) and
                    (steady_until is None or steady is None or steady < steady_until)):
                return True
        ok = bool(self._retained_plan_safe())
        if not ok:
            SafeMPC._mark_plan_dirty(self)
        else:
            self._plan_verified = True
        return ok

    @timed_callback
    def on_obstacle(self, topic, msg):
        SafeMPC._mark_plan_dirty(self)
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict) or not isinstance(value.get('id'), str):
                raise ValueError('invalid obstacle message')
            steady = time.monotonic()
            self.r3_obstacles[topic] = (value, steady)
            if self.supervisor.plan is not None:
                if not value.get('valid', False):
                    SafeMPC._stop_for_prediction_fault(
                        self, self.get_clock().now().nanoseconds * 1e-9, steady, 'obstacle prediction invalid')
                elif getattr(self.supervisor, 'plan_retained', False) and not SafeMPC._ensure_retained_plan_safe(self):
                    SafeMPC._stop_for_retained_recheck(
                        self, self.get_clock().now().nanoseconds * 1e-9, steady)
        except (ValueError, TypeError):
            self.r3_obstacles.pop(topic, None)
            if getattr(self.supervisor, 'plan_retained', False):
                SafeMPC._stop_for_prediction_fault(
                    self, self.get_clock().now().nanoseconds * 1e-9, time.monotonic(), 'retained plan prediction malformed')

    def _obstacles_for_state(self, stamp, ros, steady):
        if getattr(self, 'perception_mode', 'truth') == 'lidar_scene':
            return self._scene_for_state(stamp, ros, steady)[0]
        values = []
        for topic in self.avoidance_topics:
            item, received = self.r3_obstacles[topic]
            if (not item['valid'] or item['frame'] != SafeMPC._fixed_frame(self) or item.get('stamp_basis') != 'gazebo_world_update' or
                not 0 <= steady-received < .3 or not item['stamp'] <= stamp < item['valid_until'] or
                ros + .1 > item['valid_until'] or not math.isfinite(item['valid_until'])):
                raise ValueError('obstacle data unavailable or stale')
            values.append(item)
        if len({x['id'] for x in values}) != len(values):
            raise ValueError('duplicate obstacle IDs')
        return tuple(values)

    def _retained_plan_safe(self):
        """Recheck against the latest complete posterior and the active parent plan."""
        try:
            from .srm_shadow import recheck_remaining_plan
            sup = self.supervisor
            plan, state = sup.plan, sup.state
            ros = self.get_clock().now().nanoseconds * 1e-9
            steady = time.monotonic()
            if (plan is None or state is None or not sup.fresh(ros, steady) or
                    plan.request.epoch != sup.epoch or plan.request.goal_revision != sup.goal_revision):
                SafeMPC._mark_plan_dirty(self)
                return False
            obstacles = self._obstacles_for_state(state.stamp, ros, steady)
            end = sup.plan_end(plan)
            lidar = getattr(self, 'perception_mode', 'truth') == 'lidar_scene'
            scene_data = self._scene_for_state(state.stamp, ros, steady) if lidar else None
            outcome = recheck_remaining_plan(plan, state, ros, end, obstacles, self.r3_config, sup.speed[1],
                **({'allowed_stamp_basis':'lidar_scan', 'expected_acceleration_std':self.lidar_acceleration_std,
                    'static_obstacles':scene_data[1], 'fixed_frame':SafeMPC._fixed_frame(self)} if lidar else {}))
            # Validation may take time. Re-read the clock and all identities;
            # the existing plan and prediction deadlines never move forward.
            checked_ros = self.get_clock().now().nanoseconds * 1e-9
            checked_steady = time.monotonic()
            if (not outcome['safe'] or sup.plan is not plan or sup.state is not state or
                    sup.plan_end(plan) != end or not sup.fresh(checked_ros, checked_steady) or
                    checked_ros >= end or self._obstacles_for_state(state.stamp, checked_ros, checked_steady) != obstacles or
                    (lidar and self._scene_for_state(state.stamp, checked_ros, checked_steady) != scene_data)):
                SafeMPC._mark_plan_dirty(self)
                self.trace.emit('retained_plan_recheck_rejected', ros=checked_ros, steady=checked_steady,
                                plan_id=plan.request.plan_id, reason='margin or identity/time changed',
                                min_margin=outcome['min_margin'])
                return False
            self._plan_verified = True
            self._verified_obstacles = obstacles
            self._verified_until = scene_data[2] if lidar else min(o['valid_until'] for o in obstacles)
            r3_obs = getattr(self, 'r3_obstacles', {})
            topics = getattr(self, 'avoidance_topics', ())
            self._verified_steady_until = (self.lidar_scene[1]+self.lidar_steady_age if lidar else
                min(r3_obs[t][1] + .3 for t in topics) if topics and all(t in r3_obs for t in topics) else None)
            self.trace.emit('retained_plan_recheck', ros=checked_ros, steady=checked_steady,
                            plan_id=plan.request.plan_id, state_stamp=state.stamp,
                            posterior_stamps=[x['stamp'] for x in obstacles], end=end,
                            min_margin=outcome['min_margin'], checkpoints=outcome['times'])
            return True
        except (KeyError, TypeError, ValueError, AttributeError, ArithmeticError, LinAlgError) as exc:
            SafeMPC._mark_plan_dirty(self)
            self.trace.emit('retained_plan_recheck_rejected', reason=str(exc))
            return False

    def on_drive_event(self, msg):
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict):
                raise ValueError('event is not an object')
            encoder = getattr(self, 'lease_encoder', None)
            if (encoder is not None and event.get('event') == 'receive' and
                    event.get('session') == encoder.session and event.get('epoch') == self.supervisor.epoch):
                if event.get('reason') in ('session_zero', 'zero'):
                    self.lease_armed = True
                elif event.get('reason') in ('unarmed_session', 'old_epoch', 'epoch_or_goal'):
                    self.lease_armed = False
            self.recovery.observe(event, time.monotonic())
        except (TypeError, ValueError):
            if self.recovery.active:
                self.recovery.trigger()

    def on_odom(self, msg):
        steady = time.monotonic()
        stamp = seconds(msg.header.stamp)
        self.trace.emit('odom_received', ros=self.get_clock().now().nanoseconds*1e-9, steady=steady, stamp=stamp)
        if msg.header.frame_id != self.adapter.frame or msg.child_frame_id != self.adapter.child:
            self.odom_buffer.clear()
            self.adapter.reset()
            self.supervisor.invalidate('invalid odometry frame', True)
            return
        try:
            self.odom_buffer.put(stamp, (msg, steady))
        except ValueError as exc:
            self.adapter.reset()
            self.supervisor.invalidate(str(exc), True)
            self.trace.emit('state_invalid', ros=self.get_clock().now().nanoseconds*1e-9,
                            steady=steady, reason=str(exc))

    def drain_odom(self, now):
        for msg, steady in self.odom_buffer.ready(now):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            try:
                velocity = (velocity_in_fixed_frame(msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                            q.x, q.y, q.z, q.w, self.odom_velocity_frame)
                            if self.odom_velocity_frame != 'difference' else (None, None))
                state = self.adapter.update(seconds(msg.header.stamp), steady, msg.header.frame_id,
                                            msg.child_frame_id, p.x, p.y, q.x, q.y, q.z, q.w, *velocity)
                if state is None:
                    SafeMPC._mark_plan_dirty(self)
                    self.supervisor.invalidate('waiting for second odometry sample', True)
                else:
                    self.supervisor.set_state(state)
                    SafeMPC._mark_plan_dirty(self)
                    vx, vy = msg.twist.twist.linear.x, msg.twist.twist.linear.y
                    self.planar_speed = math.hypot(vx, vy) if math.isfinite(vx) and math.isfinite(vy) else None
                    self.planar_speed_stamp = state.stamp
                    if self.recovery.active and (self.planar_speed is None or self.planar_speed > .05):
                        self.recovery.since = None
                    self.trace.emit('state', ros=now, steady=steady, stamp=state.stamp, x=state.x,
                                    y=state.y, yaw=state.yaw, v=state.v)
            except ValueError as exc:
                self.supervisor.invalidate(str(exc), True)
                self.trace.emit('state_invalid', ros=now, steady=steady, reason=str(exc))

    def _update_clock(self, ros, steady):
        # Inspect clock and watchdog before admitting a result or submitting work.
        clock_ok = self.supervisor.observe_clock(ros, steady)
        if self.last_epoch != self.supervisor.epoch:
            self.adapter.reset()
            self.odom_buffer.clear()
            SafeMPC._mark_plan_dirty(self)
            self.last_epoch = self.supervisor.epoch
            self.lease_armed = False
            self.last_request_stamp = None
            self.goal_latched = False
            self.r3_obstacles.clear()
            if getattr(self, 'perception_mode', 'truth') == 'lidar_scene': self.lidar_scene = None
        if clock_ok:
            self.drain_odom(ros)
        else:
            self.odom_buffer.clear()
            self.adapter.reset()
        if not self.goal_latched and self.supervisor.fresh(ros, steady) and goal_reached(
                self.supervisor.state, self.goal, self.position_tolerance, self.speed_tolerance):
            self.goal_latched = True
            self.supervisor.invalidate('goal reached', True)
            self.trace.emit('goal_reached', ros=ros, steady=steady)
        if self.goal_latched:
            self.supervisor.invalidate('goal reached', True)
        return clock_ok

    def _publish_command(self, ros, v=0., omega=0., plan=None):
        # Twist is a zero-only diagnostic; the Gazebo drive consumes the
        # atomic lease message, never a bare command with no deadline.
        actual_ros = self.get_clock().now().nanoseconds * 1e-9
        if self.shadow_mode:
            v = omega = 0.
        if getattr(self, 'deployment', 'sim') == 'real' and (
                self.estop_active or self.estop_received is None or
                not 0 <= time.monotonic()-self.estop_received < .3):
            self.supervisor.stop_command(actual_ros)
            v = omega = 0.
        v = min(v, self.supervisor.speed[1])
        if (v != 0. or omega != 0.) and not getattr(self, 'lease_armed', True):
            self.supervisor.stop_command(actual_ros)
            v = omega = 0.
        try:
            if v != 0. or omega != 0.:
                if plan is None or self.supervisor.plan is not plan:
                    raise ValueError('plan identity mismatch before command')
                actual_ros = self.get_clock().now().nanoseconds * 1e-9
                data = self.lease_encoder.command(self.supervisor.epoch, actual_ros, plan.request, v, omega,
                                                  self.supervisor.plan_end(plan))
            else:
                data = self.lease_encoder.zero(self.supervisor.epoch, actual_ros)
        except (AttributeError, ValueError, OverflowError):
            if plan is not None and plan.request.prediction_deadline is not None and not self.recovery.active:
                self.recovery.trigger()
                self.trace.emit('prediction_recovery_started', ros=actual_ros, steady=time.monotonic())
            SafeMPC._mark_plan_dirty(self)
            self.supervisor.invalidate('command expired or invalid', True)
            self.supervisor.stop_command(actual_ros)
            v = omega = 0.
            data = self.lease_encoder.zero(self.supervisor.epoch, max(0., actual_ros))
        msg = Float64MultiArray()
        msg.data = data
        self.lease_publisher.publish(msg)
        self.publisher.publish(Twist())
        return v, omega, time.monotonic()

    def _submit_due(self, ros, steady, clock_ok, exclusive):
        state = self.supervisor.state
        if (not self.request_in_flight and clock_ok and exclusive and not self.goal_latched and state is not None and
                self.supervisor.fresh(ros, steady) and
                request_due(state.stamp, self.last_request_stamp, self.supervisor.dt)):
            obstacles = ()
            prediction_deadline = None
            solve_budget = self.supervisor.solve_budget
            static_obstacles, visible = None, True
            if SafeMPC._srm_enabled(self):
                try:
                    if getattr(self, 'perception_mode', 'truth') == 'lidar_scene':
                        obstacles, static_obstacles, prediction_deadline, visible = self._scene_for_state(state.stamp, ros, steady)
                        SafeMPC._update_lidar_speed_limit(self, visible, ros, steady)
                    else:
                        obstacles = self._obstacles_for_state(state.stamp, ros, steady)
                        prediction_deadline = min(o['valid_until'] for o in obstacles)
                except (KeyError, TypeError, ValueError):
                    return
                minimum_reserve = .25 if self.supervisor.plan_steps > 3 else .05
                solve_reserve = max(minimum_reserve, 1.5 * self.experiment_rtf * self._last_solve_elapsed + .02)
                active = self.supervisor.plan
                if (self.supervisor.plan_steps > 3 and active is not None and
                        ros + .1 + solve_reserve < self.supervisor.plan_end(active)):
                    # Keep executing the verified prefix until a replacement
                    # needs to start. Reserve the next lease plus solve time.
                    return
                if (active is not None and ros + .1 < self.supervisor.plan_end(active) and
                        prediction_deadline <= self.supervisor.plan_end(active) + 1e-9):
                    # A repeated prediction cannot extend the active lease.
                    # Keep the worker available for the next observation.
                    return
                # The previous solve estimates when to replace an active plan.
                # Real-time coarse-step retries must remain schedulable after a slow solve.
                preflight_reserve = min(.05, solve_reserve) if self.supervisor.dt == .2 else solve_reserve
                if ros + 0.1 + preflight_reserve > prediction_deadline + 1e-10:
                    return
                if getattr(self, 'perception_mode', 'truth') == 'lidar_scene':
                    plan_deadline = state.stamp + self.supervisor.plan_steps * self.supervisor.dt
                    solve_budget = prediction_solve_budget(
                        solve_budget, min(plan_deadline, prediction_deadline), ros, rtf=self.experiment_rtf)
                    if solve_budget is None:
                        return
            request = self.supervisor.request(ros, steady, self.goal)
            if request is not None:
                request = replace(request, plan_steps=self.supervisor.plan_steps)
                if SafeMPC._srm_enabled(self):
                    request = replace(request, fixed_frame=SafeMPC._fixed_frame(self), obstacles=obstacles,
                        prediction_deadline=prediction_deadline,
                        speed_limit=self.supervisor.speed[1], integration_digest=self.integration_digest,
                        solve_budget=solve_budget, static_obstacles=static_obstacles,
                        stamp_basis='lidar_scan' if getattr(self, 'perception_mode', 'truth') == 'lidar_scene' else 'gazebo_world_update',
                        expected_acceleration_std=self.lidar_acceleration_std if getattr(self, 'perception_mode', 'truth') == 'lidar_scene' else None)
                self.worker.submit(request)
                if hasattr(self, 'shadow_input'):
                    s = request.state
                    self.shadow_input.publish(String(data=json.dumps({'stamp': s.stamp, 'epoch': request.epoch,
                        'plan_id': request.plan_id, 'state': [s.x, s.y, s.yaw, s.v],
                        'goal': request.goal, 'previous': request.previous,
                        'speed_limit': self.supervisor.speed[1], 'state_received_steady': s.received,
                        'input_published_steady': time.monotonic()}, allow_nan=False)))
                self.request_in_flight = True
                self.trace.emit('request', ros=ros, steady=steady, plan_id=request.plan_id,
                                state_stamp=request.state.stamp, state_received=request.state.received,
                                epoch=request.epoch, goal=request.goal, previous=request.previous,
                                state=[state.x, state.y, state.yaw, state.v], obstacles=request.obstacles,
                                prediction_deadline=request.prediction_deadline, speed_limit=request.speed_limit,
                                solve_budget=request.solve_budget,
                                effective_speed_limit=request.speed_limit,
                                perception_mode=getattr(self, 'perception_mode', 'truth'), visibility_complete=visible,
                                dynamic_count=len(obstacles), static_count=len(static_obstacles) if static_obstacles is not None else None)
                self.last_request_stamp = state.stamp

    def _prediction_recovery_needed(self, ros, steady):
        if getattr(self, 'perception_mode', 'truth') == 'lidar_scene':
            return not SafeMPC._lidar_stream_healthy(self, ros, steady) or not self.request_in_flight
        topics = getattr(self, 'avoidance_topics', ())
        obs_map = getattr(self, 'r3_obstacles', None)
        if not topics or not obs_map or not self.request_in_flight:
            return True
        try:
            for topic in topics:
                item, received = obs_map[topic]
                if (not item['valid'] or not 0 <= steady - received < .3 or
                        not math.isfinite(item['valid_until']) or ros >= item['valid_until']):
                    return True
            return False
        except (KeyError, TypeError, ValueError):
            return True

    def _maybe_trigger_prediction_recovery(self, ros, steady):
        if (self.supervisor.reason == 'prediction expiry guard' and not self.recovery.active and
                SafeMPC._prediction_recovery_needed(self, ros, steady)):
            self.recovery.trigger()
            self.trace.emit('prediction_recovery_started', ros=ros, steady=steady)

    def _stationary_hold_safe(self, ros, steady):
        """Admit only a zero-output hold, using fresh current scene geometry.

        This does not accept the optimizer's failed trajectory, install a motion
        plan, refresh an old deadline, or claim that the solver converged.
        """
        from .core import Request, Result
        from .srm_shadow import recheck_remaining_plan
        sup = self.supervisor
        state = sup.state
        if (state is None or abs(state.v) >= .05 or abs(sup.sent_v) > 1e-9 or
                abs(sup.previous[1]) > 1e-9 or not sup.fresh(ros, steady)):
            return False
        try:
            obstacles, static, deadline, _ = self._scene_for_state(state.stamp, ros, steady)
            end = min(state.stamp+sup.plan_steps*sup.dt, deadline)
            if ros+.1 > end:
                return False
            request = replace(Request(sup.last_request, sup.epoch, sup.goal_revision, state, self.goal, (0.,0.), steady), state=replace(state, v=0.),
                obstacles=obstacles, prediction_deadline=deadline, static_obstacles=static,
                fixed_frame=SafeMPC._fixed_frame(self), stamp_basis='lidar_scan')
            hold = Result(request, True, True, 0., 0., 0., controls=((0.,0.),)*sup.plan_steps)
            # Enclose residual measured translation while the zero target brakes.
            inflated = tuple((x,y,r+abs(state.v)*(end-state.stamp)) for x,y,r in static)
            outcome = recheck_remaining_plan(hold, request.state, ros, end, obstacles,
                self.r3_config, sup.speed[1], allowed_stamp_basis='lidar_scan',
                expected_acceleration_std=self.lidar_acceleration_std,
                static_obstacles=inflated, fixed_frame=SafeMPC._fixed_frame(self))
            return outcome['safe']
        except (ValueError, KeyError, TypeError, AttributeError, ArithmeticError, LinAlgError):
            return False

    def _handle_failed_result(self, result, old, ros, steady, clock_ok, exclusive, must_stop, was_nonzero):
        if (getattr(self, 'deployment', 'sim') == 'real' and
                getattr(self, 'perception_mode', 'truth') == 'lidar_scene' and
                result.status >= 0 and clock_ok and exclusive and not self.recovery.active and
                not self.goal_latched and SafeMPC._stationary_hold_safe(self, ros, steady)):
            self.supervisor.invalidate('safe stationary hold')
            self.supervisor.stop_command(ros)
            self._publish_command(ros)
            self.trace.emit('safe_hold', ros=ros, steady=steady, plan_id=result.request.plan_id,
                            solver_fallback=result.fallback_reason)
            SafeMPC._emit_result_trace(self, result, ros, steady, True, held_zero=True)
            return True
        # Only the parent's active plan can be rechecked; never substitute
        # the worker's warm start or reset the original deadline.
        if (SafeMPC._srm_enabled(self) and not self.recovery.active and
                not must_stop and clock_ok and exclusive and not self.goal_latched and
                self.supervisor.plan is not None):
            try:
                checked_plan, checked_state = self.supervisor.plan, self.supervisor.state
                checked_end = self.supervisor.plan_end(checked_plan)
                safe = SafeMPC._ensure_retained_plan_safe(self, ros, steady)
                ros = self.get_clock().now().nanoseconds * 1e-9
                steady = time.monotonic()
                current = self._obstacles_for_state(checked_state.stamp, ros, steady)
                verified_obs = getattr(self, '_verified_obstacles', None)
                retained = (safe and (verified_obs is None or current == verified_obs) and
                    self.supervisor.retain_after_linesearch_failure(
                        result, ros, steady, current, self.first_step_slack_limit,
                        checked_plan, checked_state, checked_end))
            except (KeyError, TypeError, ValueError, AttributeError):
                retained = False
            if retained:
                self._plan_verified = True
                self.trace.emit('failed_replacement_retained', ros=ros, steady=steady,
                                plan_id=result.request.plan_id, retained_plan_id=old.request.plan_id,
                                retained_expires=self.supervisor.plan_end(old), status=result.status,
                                first_step_slack=result.first_step_slack)
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
                return True
        # Distinguish completed SLSQP failures and safety-guard rejections from
        # actual worker process faults (timeout/crash). Stop when there is no
        # verified retained plan, without starting or resetting a 1 s hold.
        if SafeMPC._srm_enabled(self) and result.status >= 0:
            if result.fallback_reason in ('solver_failure', 'static_solve_budget', 'dynamic_solve_budget'):
                SafeMPC._mark_plan_dirty(self)
                self.supervisor.invalidate('solver failure')
                if was_nonzero:
                    self.supervisor.stop_command(ros)
                    self._publish_command(ros)
                self.trace.emit('solver_failure_stop', ros=ros, steady=steady,
                                plan_id=result.request.plan_id, status=result.status)
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
                return True
            if result.fallback_reason in ('first_step_slack_guard', 'first_step_mean_gap_guard', 'status8_repair_guard',
                                          'repaired_constraint_guard', 'static_segment_guard', 'static_hard_floor_guard'):
                SafeMPC._mark_plan_dirty(self)
                self.supervisor.invalidate('safety guard: ' + result.fallback_reason)
                if was_nonzero:
                    self.supervisor.stop_command(ros)
                    self._publish_command(ros)
                self.trace.emit('safety_guard_stop', ros=ros, steady=steady,
                                plan_id=result.request.plan_id, status=result.status,
                                fallback_reason=result.fallback_reason)
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
                return True
        SafeMPC._mark_plan_dirty(self)
        self.recovery.trigger()
        self.supervisor.invalidate('worker failure')
        if was_nonzero:
            self.supervisor.stop_command(ros)
            self._publish_command(ros)
            self.trace.emit('result_rejection_stop', ros=ros, steady=steady,
                            published_steady=time.monotonic(), plan_id=result.request.plan_id)
        self.trace.emit('worker_recovery_started', ros=ros, steady=steady, plan_id=result.request.plan_id)
        return False

    def _pace_stopped_handoff(self, result, ros, steady):
        """Use the unplayed prefix after a slow solve, within its original expiry."""
        sup = self.supervisor
        state = sup.state
        original = result.request.state
        if (sup.plan_steps <= 3 or result.request.stamp_basis != 'lidar_scan' or
                ros - original.stamp < sup.dt or max(abs(original.v), abs(state.v)) >= .05):
            return result
        from mpc.constraints import project_controls
        from .srm_shadow import recheck_remaining_plan
        try:
            obstacles, static, deadline, _ = self._scene_for_state(state.stamp, ros, steady)
            # Reuse the current online speed bounds when applying the existing
            # feasibility projection to the re-timed prefix.
            base = self.r3_config['base']
            speed_config = replace(base, limits={**base.limits, 'speed': sup.speed})
            controls = tuple(map(tuple, project_controls(result.controls, state.v, speed_config)))
            end = min(sup.plan_end(result), deadline)
            if ros + .1 > end:
                return result
            request = replace(result.request, state=state, prediction_deadline=end,
                              static_obstacles=static)
            paced = replace(result, request=request, controls=controls, a=controls[0][0], omega=controls[0][1])
            check = recheck_remaining_plan(
                paced, state, ros, end, obstacles, self.r3_config, sup.speed[1],
                allowed_stamp_basis='lidar_scan', expected_acceleration_std=self.lidar_acceleration_std,
                static_obstacles=static, fixed_frame=SafeMPC._fixed_frame(self))
            if check['safe']:
                self.trace.emit('paced_stopped_handoff', ros=ros, steady=steady,
                                plan_id=request.plan_id, execution_stamp=state.stamp, expires=end,
                                controls=controls, min_margin=check['min_margin'])
                return paced
        except (KeyError, TypeError, ValueError, ArithmeticError, LinAlgError):
            pass
        return result

    def _publish_plan_handoff(self, result, ros, steady, accepted, was_nonzero):
        if was_nonzero and (not accepted or getattr(self, 'stop_on_plan_switch', False)):
            # Rejected results stop immediately. An accepted replacement may
            # leave the old command only until its unchanged driver deadline.
            self.supervisor.stop_command(ros)
            self._publish_command(ros)
            self.trace.emit('plan_switch_stop' if accepted else 'result_rejection_stop',
                            ros=ros, steady=steady, published_steady=time.monotonic(),
                            plan_id=result.request.plan_id)
        elif accepted and not getattr(self, 'stop_on_plan_switch', False):
            # Carry or advance the speed target under the NEW verified plan,
            # with its own angular control and original lease. When the
            # remaining prediction window would defer the next 20 Hz tick,
            # handoff_command integrates acceleration immediately to prevent
            # zero-speed starvation.
            v, omega = self.supervisor.handoff_command(result, ros)
            v, omega, published = self._publish_command(ros, v, omega, plan=result)
            if self.shadow_mode:
                self.supervisor.previous = (0., 0.)
                self.supervisor.sent_v = 0.
                self.supervisor.v_horizon = None
            self.trace.emit('plan_handoff', ros=ros, steady=steady, published_steady=published,
                            plan_id=result.request.plan_id, v=v, omega=omega,
                            expires=self.supervisor.plan_end(result))

    def _emit_result_trace(self, result, ros, steady, accepted, held_zero=False):
        self.trace.emit('result', ros=ros, steady=steady, plan_id=result.request.plan_id,
                        state_stamp=result.request.state.stamp, submitted=result.request.submitted,
                        elapsed=result.elapsed, end_to_end=steady-result.request.submitted,
                        expires=self.supervisor.plan_end(result), controls=result.controls,
                        success=result.success, solver_success=result.solver_success,
                        solver_elapsed=result.solver_elapsed, solver_accepted=result.accepted, accepted=accepted,
                        held_zero=held_zero, control_outcome='safe_hold' if held_zero else 'motion_plan' if accepted else 'rejected',
                        worker_started=result.worker_started, worker_finished=result.worker_finished,
                        parent_received=result.parent_received, state_received=result.request.state.received,
                        status=result.status, nfev=result.nfev, njev=result.njev, message=result.message, reason=self.supervisor.reason,
                        risk_cost=result.risk_cost, costs=dict(result.costs),
                        theta=result.theta, fallback_reason=result.fallback_reason,
                        sigma_end=result.sigma_end, clearance_end=result.clearance_end, theta_end=result.theta_end,
                        raw_violation=result.raw_violation, first_step_slack=result.first_step_slack,
                        iterations=result.iterations, warm_started=result.warm_started,
                        homotopy=result.homotopy,
                        a=result.a if math.isfinite(result.a) else None,
                        omega=result.omega if math.isfinite(result.omega) else None,
                        predicted=result.predicted if all(all(math.isfinite(v) for v in row) for row in result.predicted) else (),
                        **dict(result.cost_terms))

    @timed_callback
    def on_result(self):
        # This steady timer is also an independent early-expiry watchdog.  It
        # never waits for the worker, and can publish zero between 20 Hz ticks.
        ros, steady = self.get_clock().now().nanoseconds * 1e-9, time.monotonic()
        self.trace.emit('watchdog_tick', ros=ros, steady=steady)
        was_nonzero = self.supervisor.sent_v != 0. or self.supervisor.previous[1] != 0.
        clock_ok = self._update_clock(ros, steady)
        exclusive = SafeMPC._command_ownership_ok(self, steady)
        if (getattr(self, 'perception_mode', 'truth') == 'lidar_scene' and
                not SafeMPC._lidar_stream_healthy(self, ros, steady) and
                (self.supervisor.plan is not None or self.request_in_flight) and not self.recovery.active):
            SafeMPC._stop_for_prediction_fault(self, ros, steady, 'lidar stream unavailable or stale')
        result = self.worker.poll()
        if result is not None and getattr(self, 'perception_mode', 'truth') == 'lidar_scene':
            try:
                latest, static, _, _ = self._scene_for_state(self.supervisor.state.stamp, ros, steady)
                old_ids = {o['id'] for o in result.request.obstacles}
                if not {o['id'] for o in latest}.issubset(old_ids):
                    raise ValueError('new dynamic obstacle while solving')
                if (static != result.request.static_obstacles and result.accepted and result.success and
                        not SafeMPC._static_plan_safe(self, result, static, ros, steady, new_plan=True)):
                    raise ValueError('unsafe static obstacles while solving')
                if (result.request.speed_limit is not None and
                        (result.request.speed_limit != self.supervisor.speed[1] if getattr(self, 'deployment', 'sim') == 'sim'
                         else self.supervisor.speed[1] > result.request.speed_limit + 1e-9)):
                    raise ValueError('speed limit increased while solving')
            except (AttributeError, KeyError, TypeError, ValueError) as exc:
                self.supervisor.invalidate('scene changed while solving', True)
                self.supervisor.stop_command(ros); self._publish_command(ros)
                self.trace.emit('scene_changed_stop', ros=ros, steady=steady,
                                plan_id=result.request.plan_id, reason=str(exc))
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
                result = None
                self.request_in_flight = False
        if result is not None:
            self.request_in_flight = False
            if result.request.goal_revision != self.supervisor.goal_revision:
                self.trace.emit('old_goal_result_discarded', ros=ros, steady=steady,
                                plan_id=result.request.plan_id)
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
                result = None
        if result is not None:
            if result.status >= 0 and math.isfinite(result.elapsed):
                self._last_solve_elapsed = max(0.0, float(result.elapsed))
        # A replacement already in the result queue may be validated at the
        # same callback as the old lease deadline. Do that before expiring the
        # old plan; the replacement still keeps its own original deadline.
        preaccepted = None
        old = self.supervisor.plan
        if (result is not None and result.accepted and result.success and old is not None and
                not self.recovery.active and clock_ok and exclusive and not self.goal_latched and
                self.supervisor.fresh(ros, steady) and
                ros + self.supervisor.expiry_margin >= self.supervisor.plan_end(old)):
            preaccepted = self.supervisor.accept(result, ros, steady)
            if preaccepted:
                SafeMPC._mark_plan_dirty(self)
        must_stop = self.supervisor.watchdog(ros, steady, exclusive) or not clock_ok
        if must_stop:
            SafeMPC._maybe_trigger_prediction_recovery(self, ros, steady)
        if must_stop and was_nonzero:
            self.supervisor.stop_command(ros)
            self._publish_command(ros)
            self.trace.emit('watchdog_stop', ros=ros, steady=steady,
                            published_steady=time.monotonic(), reason=self.supervisor.reason)
        if result is not None and (not result.accepted or not result.success):
            if SafeMPC._handle_failed_result(self, result, old, ros, steady, clock_ok, exclusive, must_stop, was_nonzero):
                # Failure handling can recheck predictions and publish a stop;
                # never stamp the next request with the callback's old time.
                next_ros = self.get_clock().now().nanoseconds * 1e-9
                next_steady = time.monotonic()
                next_clock_ok = self._update_clock(next_ros, next_steady)
                next_exclusive = SafeMPC._command_ownership_ok(self, next_steady)
                self._submit_due(next_ros, next_steady, next_clock_ok, next_exclusive)
                return
            was_nonzero = False
        ready = self.recovery.ready(steady, self.supervisor.fresh(ros, steady) and
                                    self.supervisor.state is not None and
                                    getattr(self, '_feedback_owner_ok', False) and
                                    self.planar_speed_stamp == self.supervisor.state.stamp, self.planar_speed)
        if result is not None and result.accepted and result.success and self.recovery.active and not ready:
            self.trace.emit('worker_recovery_wait', ros=ros, steady=steady, plan_id=result.request.plan_id)
            SafeMPC._emit_result_trace(self, result, ros, steady, False)
            self._submit_due(ros, steady, clock_ok, exclusive)
            return
        # A stop caused by the previous plan's expiry must not discard a
        # separately completed, still-valid replacement. All normal result
        # checks remain in accept(); unsafe clock/state/ownership still stop.
        unsafe = (not clock_ok or not exclusive or self.goal_latched or
                  not self.supervisor.fresh(ros, steady))
        if result is None or (must_stop and unsafe):
            if result is not None:
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
            if (not must_stop and not unsafe and getattr(self.supervisor, 'plan_retained', False) and
                    not SafeMPC._ensure_retained_plan_safe(self, ros, steady)):
                SafeMPC._stop_for_retained_recheck(self, ros, steady)
            self._submit_due(ros, steady, clock_ok, exclusive)
            return
        accepted = preaccepted if preaccepted is not None else self.supervisor.accept(result, ros, steady)
        if accepted:
            SafeMPC._mark_plan_dirty(self)
            if hasattr(self, 'plan_publisher'):
                SafeMPC._publish_predicted_path(self, result)
        if not accepted and self.supervisor.reason == 'replacement too short for lease':
            if getattr(self.supervisor, 'plan_retained', False) and not SafeMPC._ensure_retained_plan_safe(self, ros, steady):
                SafeMPC._stop_for_retained_recheck(self, ros, steady)
            self.trace.emit('replacement_skipped', ros=ros, steady=steady, plan_id=result.request.plan_id,
                            reason=self.supervisor.reason, prediction_deadline=result.request.prediction_deadline)
            SafeMPC._emit_result_trace(self, result, ros, steady, False)
            self._submit_due(ros, steady, clock_ok, exclusive)
            return
        if (not accepted and result.status >= 0 and 'solve_timeout' in self.supervisor.reason):
            self.trace.emit('completed_solve_late', ros=ros, steady=steady, plan_id=result.request.plan_id)
        if accepted and self.recovery.active:
            self.recovery.release()
            self.trace.emit('worker_recovery_complete', ros=ros, steady=steady, plan_id=result.request.plan_id)
        if accepted:
            self.supervisor.plan = SafeMPC._pace_stopped_handoff(self, result, ros, steady)
        handoff = self.supervisor.plan if accepted else result
        SafeMPC._publish_plan_handoff(self, handoff, ros, steady, accepted, was_nonzero)
        SafeMPC._emit_result_trace(self, result, ros, steady, accepted)
        self._submit_due(ros, steady, clock_ok, exclusive)

    @timed_callback
    def on_tick(self):
        ros, steady = self.get_clock().now().nanoseconds * 1e-9, time.monotonic()
        clock_ok = self._update_clock(ros, steady)
        # DDS cannot enforce ownership; a detected competing writer forces stop.
        exclusive = SafeMPC._command_ownership_ok(self, steady)
        if not clock_ok or not exclusive:
            self.supervisor.invalidate('clock or command ownership invalid', True)
        if getattr(self.supervisor, 'plan_retained', False):
            if self.supervisor.watchdog(ros, steady, exclusive):
                SafeMPC._maybe_trigger_prediction_recovery(self, ros, steady)
            elif not SafeMPC._ensure_retained_plan_safe(self, ros, steady):
                SafeMPC._stop_for_retained_recheck(self, ros, steady)
                return
        plan = self.supervisor.plan
        if (plan is not None and plan.request.prediction_deadline is not None and
                ros < self.supervisor.plan_end(plan) and
                ros + .1 > self.supervisor.plan_end(plan) + 1e-10 and
                not self.supervisor.watchdog(ros, steady, exclusive)):
            # Existing driver lease cannot exceed this plan's prediction end.
            # Leave it unchanged while an in-flight replacement may arrive.
            self.trace.emit('lease_refresh_deferred', ros=ros, steady=steady,
                            plan_id=plan.request.plan_id, expires=self.supervisor.plan_end(plan))
            return
        cmd = self.supervisor.tick(ros, steady, exclusive)
        SafeMPC._maybe_trigger_prediction_recovery(self, ros, steady)
        v, omega, published_steady = self._publish_command(ros, *cmd, plan=self.supervisor.plan)
        if self.shadow_mode:
            # Keep optimization history tied to the zero command actually published.
            self.supervisor.previous = (0., 0.)
            self.supervisor.sent_v = 0.
        plan = self.supervisor.plan
        state = self.supervisor.state
        self.trace.emit('tick', ros=ros, steady=steady, published_steady=published_steady,
                        v=v, omega=omega, candidate_v=cmd[0], candidate_omega=cmd[1], shadow=self.shadow_mode,
                        reason=self.supervisor.reason, epoch=self.supervisor.epoch,
                        state_fresh=self.supervisor.fresh(ros, steady),
                        state_ros_age=ros-state.stamp if state else None,
                        odom_steady_age=steady-state.received if state else None,
                        plan_id=plan.request.plan_id if plan else None,
                        expires=self.supervisor.plan_end(plan) if plan else None,
                        a=plan.a if plan else None)
        if self.supervisor.reason != self.last_reason:
            self.get_logger().info('controller: ' + self.supervisor.reason)
            self.last_reason = self.supervisor.reason

    def destroy_node(self):
        self.worker.close()
        self.trace.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SafeMPC()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
