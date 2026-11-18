"""Single ROS adapter/supervisor: only this node publishes final commands."""
import hashlib
import math
from pathlib import Path
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import yaml

from .core import OdomBuffer, StateAdapter, Supervisor
from .worker import SolverWorker
from .trace import Trace


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class SafeMPC(Node):
    def __init__(self):
        super().__init__('safe_mpc_controller')
        self.declare_parameter('stage1_root', '')
        self.declare_parameter('goal_x', 5.0)
        self.declare_parameter('goal_y', 3.0)
        self.declare_parameter('odom_topic', '/ground_truth/odom')
        self.declare_parameter('frame', 'world')
        self.declare_parameter('child_frame', 'base_link')
        self.declare_parameter('trace_path', '')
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
        self.supervisor = Supervisor(dt=float(model['dt']), speed=tuple(limits['speed']),
                                     acceleration=tuple(limits['acceleration']), yaw_rate=tuple(limits['yaw_rate']))
        self.odom_buffer = OdomBuffer()
        self.adapter = StateAdapter(self.get_parameter('frame').value, self.get_parameter('child_frame').value,
                                    limits['speed'][1])
        self.goal = (float(self.get_parameter('goal_x').value), float(self.get_parameter('goal_y').value))
        if not all(math.isfinite(x) for x in self.goal):
            raise ValueError('goal must be finite')
        self.trace = Trace(self.get_parameter('trace_path').value)
        self.worker = SolverWorker(str(root), config_digest=config_digest)
        self.publisher = self.create_publisher(Twist, '/jackal/cmd_vel', 10)
        self.subscription = self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(0.05, self.on_tick, clock=self.steady_clock)
        self.last_request_stamp = None
        self.last_epoch = self.supervisor.epoch
        self.last_reason = None
        self.add_on_set_parameters_callback(self.on_parameters)

    def on_parameters(self, parameters):
        fixed = {'stage1_root', 'goal_x', 'goal_y', 'odom_topic', 'frame', 'child_frame', 'use_sim_time', 'trace_path'}
        if any(param.name in fixed for param in parameters):
            return SetParametersResult(successful=False, reason='R0 parameters are fixed at startup')
        return SetParametersResult(successful=True)

    def on_odom(self, msg):
        steady = time.monotonic()
        stamp = seconds(msg.header.stamp)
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
                state = self.adapter.update(seconds(msg.header.stamp), steady, msg.header.frame_id,
                                            msg.child_frame_id, p.x, p.y, q.x, q.y, q.z, q.w)
                if state is None:
                    self.supervisor.invalidate('waiting for second odometry sample', True)
                else:
                    self.supervisor.set_state(state)
                    self.trace.emit('state', ros=now, steady=steady, stamp=state.stamp, x=state.x,
                                    y=state.y, yaw=state.yaw, v=state.v)
            except ValueError as exc:
                self.supervisor.invalidate(str(exc), True)
                self.trace.emit('state_invalid', ros=now, steady=steady, reason=str(exc))

    def on_tick(self):
        ros, steady = self.get_clock().now().nanoseconds * 1e-9, time.monotonic()
        # Inspect clock and watchdog before admitting a result or submitting work.
        clock_ok = self.supervisor.observe_clock(ros, steady)
        if self.last_epoch != self.supervisor.epoch:
            self.adapter.reset()
            self.odom_buffer.clear()
            self.last_epoch = self.supervisor.epoch
            self.last_request_stamp = None
        if clock_ok:
            self.drain_odom(ros)
        else:
            self.odom_buffer.clear()
            self.adapter.reset()
        # DDS cannot enforce ownership; a detected competing writer forces stop.
        exclusive = self.count_publishers('/jackal/cmd_vel') <= 1
        if not clock_ok or not exclusive:
            self.supervisor.invalidate('clock or command ownership invalid', True)
        result = self.worker.poll()
        if result is not None and clock_ok and exclusive:
            accepted = self.supervisor.accept(result, ros, steady)
            self.trace.emit('result', ros=ros, steady=steady, plan_id=result.request.plan_id,
                            state_stamp=result.request.state.stamp, submitted=result.request.submitted,
                            elapsed=result.elapsed, end_to_end=steady-result.request.submitted,
                            expires=result.request.state.stamp+self.supervisor.dt,
                            success=result.success, solver_accepted=result.accepted, accepted=accepted,
                            status=result.status, message=result.message, reason=self.supervisor.reason,
                            a=result.a if math.isfinite(result.a) else None,
                            omega=result.omega if math.isfinite(result.omega) else None,
                            predicted=result.predicted if all(all(math.isfinite(v) for v in row) for row in result.predicted) else ())
        cmd = self.supervisor.tick(ros, steady, exclusive)
        msg = Twist()
        msg.linear.x, msg.angular.z = cmd
        self.publisher.publish(msg)
        plan = self.supervisor.plan
        self.trace.emit('tick', ros=ros, steady=steady, v=cmd[0], omega=cmd[1],
                        reason=self.supervisor.reason, epoch=self.supervisor.epoch,
                        plan_id=plan.request.plan_id if plan else None,
                        expires=plan.request.state.stamp+self.supervisor.dt if plan else None,
                        a=plan.a if plan else None)
        if self.supervisor.reason != self.last_reason:
            self.get_logger().info('controller: ' + self.supervisor.reason)
            self.last_reason = self.supervisor.reason
        state = self.supervisor.state
        if clock_ok and exclusive and state is not None and (self.last_request_stamp is None or
                state.stamp - self.last_request_stamp >= self.supervisor.dt - 1e-6):
            request = self.supervisor.request(ros, steady, self.goal)
            if request is not None:
                self.worker.submit(request)
                self.trace.emit('request', ros=ros, steady=steady, plan_id=request.plan_id, state_stamp=request.state.stamp, epoch=request.epoch, goal=request.goal, previous=request.previous)
                self.last_request_stamp = state.stamp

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
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
