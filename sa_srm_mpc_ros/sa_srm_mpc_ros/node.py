"""Single ROS adapter/supervisor: only this node publishes final commands."""
import hashlib
import json
import math
import os
from pathlib import Path
import time
from urllib.parse import urlparse

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray, String
import yaml

from .core import OdomBuffer, StateAdapter, Supervisor, WorkerRecovery, goal_reached
from .worker import SolverWorker
from .trace import Trace
from .lease_protocol import ShadowLeaseEncoder


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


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
        self.declare_parameter('frame', 'world')
        self.declare_parameter('child_frame', 'base_link')
        self.declare_parameter('odom_velocity_frame', 'difference')
        self.declare_parameter('trace_path', '')
        self.declare_parameter('shadow_mode', True)
        self.declare_parameter('command_speed_limit', 1.0)
        self.declare_parameter('position_tolerance', -1.0)
        root = Path(self.get_parameter('stage1_root').value).resolve()
        if not (root / 'mpc' / 'mpc_solver.py').is_file():
            raise ValueError('stage1_root must point to the original project root')
        config_file = root / 'config.yaml'
        config_bytes = config_file.read_bytes()
        config = yaml.safe_load(config_bytes)
        model, limits = config['model'], config['limits']
        if abs(float(model['dt']) - 0.1) > 1e-9:
            raise ValueError('R0 expects Stage 1 model dt=0.1')
        config_digest = hashlib.sha256(config_bytes).hexdigest()
        self.get_logger().info('Stage 1 root: %s; config SHA-256: %s' % (root, config_digest))
        speed_cap = float(self.get_parameter('command_speed_limit').value)
        if not math.isfinite(speed_cap) or not limits['speed'][0] < speed_cap <= limits['speed'][1]:
            raise ValueError('command_speed_limit must be within Stage 1 speed bounds')
        self.supervisor = Supervisor(dt=float(model['dt']), speed=(limits['speed'][0], speed_cap),
                                     acceleration=tuple(limits['acceleration']), yaw_rate=tuple(limits['yaw_rate']),
                                     expiry_margin=0., command_step=.05)
        self.odom_buffer = OdomBuffer()
        self.adapter = StateAdapter(self.get_parameter('frame').value, self.get_parameter('child_frame').value,
                                    limits['speed'][1])
        self.odom_velocity_frame = self.get_parameter('odom_velocity_frame').value
        if self.odom_velocity_frame not in ('world', 'difference'):
            raise ValueError('odom_velocity_frame must be world or difference')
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
        require_isolated_simulation(self.shadow_mode, self.get_parameter('use_sim_time').value, os.environ)
        self.trace = Trace(self.get_parameter('trace_path').value)
        self.worker = SolverWorker(str(root), config_digest=config_digest)
        self.recovery = WorkerRecovery()
        self.planar_speed = None
        self.planar_speed_stamp = None
        self.create_subscription(String, '/sa_srm_mpc/lease_events', self.on_drive_event,
            QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.publisher = self.create_publisher(Twist, '/jackal/cmd_vel', 10)
        self.lease_publisher = self.create_publisher(Float64MultiArray, '/sa_srm_mpc/leased_cmd', 1)
        self.lease_encoder = ShadowLeaseEncoder()
        self.subscription = self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.on_tick, clock=self.steady_clock)
        self.result_timer = self.create_timer(0.01, self.on_result, clock=self.steady_clock)
        self.last_request_stamp = None
        self.request_in_flight = False
        self.last_epoch = self.supervisor.epoch
        self.last_reason = None
        self.add_on_set_parameters_callback(self.on_parameters)

    def on_parameters(self, parameters):
        fixed = {'stage1_root', 'goal_x', 'goal_y', 'odom_topic', 'frame', 'child_frame', 'odom_velocity_frame', 'use_sim_time', 'trace_path', 'shadow_mode', 'command_speed_limit', 'position_tolerance'}
        if any(param.name in fixed for param in parameters):
            return SetParametersResult(successful=False, reason='R0 parameters are fixed at startup')
        return SetParametersResult(successful=True)

    def on_drive_event(self, msg):
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict):
                raise ValueError('event is not an object')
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
                velocity = ((msg.twist.twist.linear.x, msg.twist.twist.linear.y)
                            if self.odom_velocity_frame == 'world' else (None, None))
                state = self.adapter.update(seconds(msg.header.stamp), steady, msg.header.frame_id,
                                            msg.child_frame_id, p.x, p.y, q.x, q.y, q.z, q.w, *velocity)
                if state is None:
                    self.supervisor.invalidate('waiting for second odometry sample', True)
                else:
                    self.supervisor.set_state(state)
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
            self.last_epoch = self.supervisor.epoch
            self.last_request_stamp = None
            self.goal_latched = False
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
        try:
            if v != 0. or omega != 0.:
                data = self.lease_encoder.command(self.supervisor.epoch, actual_ros, plan.request, v, omega)
            else:
                data = self.lease_encoder.zero(self.supervisor.epoch, actual_ros)
        except (AttributeError, ValueError, OverflowError):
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
            request = self.supervisor.request(ros, steady, self.goal)
            if request is not None:
                self.worker.submit(request)
                self.request_in_flight = True
                self.trace.emit('request', ros=ros, steady=steady, plan_id=request.plan_id,
                                state_stamp=request.state.stamp, state_received=request.state.received,
                                epoch=request.epoch, goal=request.goal, previous=request.previous)
                self.last_request_stamp = state.stamp

    def on_result(self):
        # This steady timer is also an independent early-expiry watchdog.  It
        # never waits for the worker, and can publish zero between 20 Hz ticks.
        ros, steady = self.get_clock().now().nanoseconds * 1e-9, time.monotonic()
        self.trace.emit('watchdog_tick', ros=ros, steady=steady)
        was_nonzero = self.supervisor.sent_v != 0. or self.supervisor.previous[1] != 0.
        clock_ok = self._update_clock(ros, steady)
        exclusive = (self.count_publishers('/jackal/cmd_vel') <= 1 and
                     self.count_publishers('/sa_srm_mpc/leased_cmd') <= 1)
        result = self.worker.poll()
        if result is not None:
            self.request_in_flight = False
        # A replacement already in the result queue may be validated at the
        # same callback as the old lease deadline. Do that before expiring the
        # old plan; the replacement still keeps its own original deadline.
        preaccepted = None
        old = self.supervisor.plan
        if (result is not None and result.accepted and result.success and old is not None and
                not self.recovery.active and clock_ok and exclusive and not self.goal_latched and
                self.supervisor.fresh(ros, steady) and
                ros + self.supervisor.expiry_margin >= old.request.state.stamp + self.supervisor.dt):
            preaccepted = self.supervisor.accept(result, ros, steady)
        must_stop = self.supervisor.watchdog(ros, steady, exclusive) or not clock_ok
        if must_stop and was_nonzero:
            self.supervisor.stop_command(ros)
            self._publish_command(ros)
            self.trace.emit('watchdog_stop', ros=ros, steady=steady,
                            published_steady=time.monotonic(), reason=self.supervisor.reason)
        if result is not None and (not result.accepted or not result.success):
            self.recovery.trigger()
            self.supervisor.invalidate('worker failure')
            if was_nonzero:
                self.supervisor.stop_command(ros)
                self._publish_command(ros)
                self.trace.emit('result_rejection_stop', ros=ros, steady=steady,
                                published_steady=time.monotonic(), plan_id=result.request.plan_id)
                was_nonzero = False
            self.trace.emit('worker_recovery_started', ros=ros, steady=steady, plan_id=result.request.plan_id)
        ready = self.recovery.ready(steady, self.supervisor.fresh(ros, steady) and
                                    self.supervisor.state is not None and
                                    self.count_publishers('/sa_srm_mpc/lease_events') == 1 and
                                    self.planar_speed_stamp == self.supervisor.state.stamp, self.planar_speed)
        if result is not None and result.accepted and result.success and self.recovery.active and not ready:
            self.trace.emit('worker_recovery_wait', ros=ros, steady=steady, plan_id=result.request.plan_id)
            self._submit_due(ros, steady, clock_ok, exclusive)
            return
        # A stop caused by the previous plan's expiry must not discard a
        # separately completed, still-valid replacement. All normal result
        # checks remain in accept(); unsafe clock/state/ownership still stop.
        unsafe = (not clock_ok or not exclusive or self.goal_latched or
                  not self.supervisor.fresh(ros, steady))
        if result is None or (must_stop and unsafe):
            self._submit_due(ros, steady, clock_ok, exclusive)
            return
        accepted = preaccepted if preaccepted is not None else self.supervisor.accept(result, ros, steady)
        if accepted and self.recovery.active:
            self.recovery.release()
            self.trace.emit('worker_recovery_complete', ros=ros, steady=steady, plan_id=result.request.plan_id)
        if was_nonzero and (not accepted or getattr(self, 'stop_on_plan_switch', False)):
            # Rejected results stop immediately. An accepted replacement may
            # leave the old command only until its unchanged driver deadline.
            self.supervisor.stop_command(ros)
            self._publish_command(ros)
            self.trace.emit('plan_switch_stop' if accepted else 'result_rejection_stop',
                            ros=ros, steady=steady, published_steady=time.monotonic(),
                            plan_id=result.request.plan_id)
        elif accepted and not getattr(self, 'stop_on_plan_switch', False):
            # Carry the already-applied speed target forward under the NEW
            # verified plan, with its own angular control and original lease.
            # Acceleration integration remains exclusively on the 20 Hz tick.
            v, omega = self.supervisor.sent_v, result.omega
            # This handoff does not update the speed target. Preserve both the
            # last 20 Hz acceleration and its timestamp; treating each lease
            # refresh as a velocity update corrupts the solver's previous input.
            self.supervisor.previous = (self.supervisor.previous[0], omega)
            v, omega, published = self._publish_command(ros, v, omega, plan=result)
            if self.shadow_mode:
                self.supervisor.previous = (0., 0.)
                self.supervisor.sent_v = 0.
            self.trace.emit('plan_handoff', ros=ros, steady=steady, published_steady=published,
                            plan_id=result.request.plan_id, v=v, omega=omega,
                            expires=result.request.state.stamp+self.supervisor.dt)
        self.trace.emit('result', ros=ros, steady=steady, plan_id=result.request.plan_id,
                        state_stamp=result.request.state.stamp, submitted=result.request.submitted,
                        elapsed=result.elapsed, end_to_end=steady-result.request.submitted,
                        expires=result.request.state.stamp+self.supervisor.dt,
                        success=result.success, solver_accepted=result.accepted, accepted=accepted,
                        worker_started=result.worker_started, worker_finished=result.worker_finished,
                        parent_received=result.parent_received, state_received=result.request.state.received,
                        status=result.status, nfev=result.nfev, njev=result.njev, message=result.message, reason=self.supervisor.reason,
                        a=result.a if math.isfinite(result.a) else None,
                        omega=result.omega if math.isfinite(result.omega) else None,
                        predicted=result.predicted if all(all(math.isfinite(v) for v in row) for row in result.predicted) else ())
        self._submit_due(ros, steady, clock_ok, exclusive)


    def on_tick(self):
        ros, steady = self.get_clock().now().nanoseconds * 1e-9, time.monotonic()
        clock_ok = self._update_clock(ros, steady)
        # DDS cannot enforce ownership; a detected competing writer forces stop.
        exclusive = (self.count_publishers('/jackal/cmd_vel') <= 1 and
                     self.count_publishers('/sa_srm_mpc/leased_cmd') <= 1)
        if not clock_ok or not exclusive:
            self.supervisor.invalidate('clock or command ownership invalid', True)
        cmd = self.supervisor.tick(ros, steady, exclusive)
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
                        expires=plan.request.state.stamp+self.supervisor.dt if plan else None,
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
