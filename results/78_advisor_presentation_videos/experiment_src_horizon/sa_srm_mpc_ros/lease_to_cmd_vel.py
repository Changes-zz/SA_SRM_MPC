"""Deadline-aware Twist output. Drive remains disabled until explicitly enabled.

The base driver must have its own command timeout: a killed process cannot send zero.
Steady timestamps in the existing lease protocol require controller and adapter
on the same host (or in the same monotonic clock namespace).
"""
import json
import math
import os
import time
from .deployment import require_deployment


class LeaseCommandGate:
    """ROS-independent session/replay, dual-clock deadline and e-stop gate."""
    def __init__(self, speed_limit=.3, enabled=False, require_estop=True):
        if not math.isfinite(speed_limit) or not 0 < speed_limit <= 1.:
            raise ValueError('invalid speed limit')
        self.speed_limit, self.enabled, self.require_estop = speed_limit, enabled, require_estop
        self.session = self.epoch = self.goal = self.seq = self.plan = 0
        self.retired = set()
        self.current = None
        self.last_clock = None
        self.estop = True
        self.estop_received = None
        self.reason = 'initializing'

    def stop(self, reason):
        self.current = None
        self.reason = reason
        return False, reason

    def estop_update(self, active, steady):
        self.estop, self.estop_received = bool(active), steady
        if active: self.stop('emergency_stop')

    def receive(self, data, ros, steady):
        try:
            if len(data) != 11 or not all(math.isfinite(x) for x in (*data, ros, steady)):
                return self.stop('malformed')
            session, epoch, goal, plan, seq, stamp, expires, v, omega, emitted, published = data
            if any(v != int(v) or not 0 <= v < 2**53 for v in data[:5]) or session <= 0 or seq <= 0:
                return self.stop('invalid_id')
            if v == 0. and omega == 0.:
                self.stop('zero')
                if session != self.session:
                    if session in self.retired or len(self.retired) >= 128:
                        return self.stop('retired_session')
                    if self.session: self.retired.add(self.session)
                    self.session, self.epoch, self.goal, self.seq, self.plan = session, epoch, goal, seq, 0
                    return True, 'session_zero'
                if epoch < self.epoch or (epoch == self.epoch and seq <= self.seq):
                    return self.stop('old_sequence')
                if epoch > self.epoch: self.plan = 0
                self.epoch, self.goal, self.seq = epoch, goal, seq
                return True, 'zero'
            if session != self.session or not self.session:
                return self.stop('unarmed_session')
            if epoch != self.epoch or goal != self.goal:
                return self.stop('epoch_or_goal')
            if seq <= self.seq: return self.stop('old_sequence')
            self.seq = seq
            if plan <= 0 or plan < self.plan: return self.stop('old_plan')
            if (abs(expires-(stamp+.1)) > 1e-8 or stamp <= 0 or not stamp <= emitted <= ros+1e-9 or
                    not ros < expires or emitted >= expires or not 0 <= steady-published < .1):
                return self.stop('expired_or_invalid_time')
            if not 0 <= v <= self.speed_limit or abs(omega) > 1.5:
                return self.stop('limits')
            self.plan = plan
            self.current = (expires, published+.1, v, omega)
            self.reason = 'accepted'
            return True, 'accepted'
        except (TypeError, ValueError, OverflowError):
            return self.stop('malformed')

    def command(self, ros, steady):
        if not all(math.isfinite(x) for x in (ros, steady)) or ros <= 0:
            self.stop('invalid_clock')
        elif self.last_clock is not None and (ros < self.last_clock[0]-1e-9 or
                steady < self.last_clock[1] or steady-self.last_clock[1] > .2):
            self.stop('clock_reset_or_pause')
            self.session = 0  # Require a fresh zero handshake.
        self.last_clock = (ros, steady)
        if not self.enabled:
            self.stop('drive_disabled')
        if self.require_estop and (self.estop or self.estop_received is None or
                                   not 0 <= steady-self.estop_received < .3):
            self.stop('emergency_stop_or_stale')
        if self.current is not None:
            expires, deadline, v, omega = self.current
            # Account for the next 10 ms output tick. Never renew the lease here.
            if ros+.01+1e-9 >= expires or steady+.01 >= deadline:
                self.stop('expired')
            else:
                return v, omega
        return 0., 0.


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.clock import Clock, ClockType
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Float64MultiArray, String, Bool

    class Adapter(Node):
        def __init__(self):
            super().__init__('lease_to_cmd_vel')
            defaults = {'deployment':'real', 'drive_enabled':False, 'speed_limit':.3,
                        'operator_confirmed':False, 'estop_available':False,
                        'lease_topic':'/sa_srm_mpc/leased_cmd', 'cmd_topic':'/sa_srm_mpc/dryrun/cmd_vel',
                        'drive_event_topic':'/sa_srm_mpc/lease_events', 'estop_topic':'/emergency_stop'}
            for k,v in defaults.items(): self.declare_parameter(k,v)
            p = lambda k:self.get_parameter(k).value
            require_deployment(p('deployment'), not p('drive_enabled'), self.get_parameter('use_sim_time').value,
                               p('speed_limit'), p('operator_confirmed'), p('estop_available'), os.environ)
            if p('lease_topic') == p('cmd_topic'): raise ValueError('lease and output topics must differ')
            self.gate = LeaseCommandGate(p('speed_limit'), p('drive_enabled'), p('deployment')=='real')
            self.publisher = self.create_publisher(Twist, p('cmd_topic'), 1)
            self.events = self.create_publisher(String, p('drive_event_topic'),
                QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.event_seq = 0
            self.create_subscription(Float64MultiArray,p('lease_topic'),self.receive,1)
            self.create_subscription(Bool,p('estop_topic'),self.estop,1)
            self.owner_next = 0.
            self.owner_fault = False
            self.create_timer(.01,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
            from rcl_interfaces.msg import SetParametersResult
            self.add_on_set_parameters_callback(lambda ps:SetParametersResult(successful=False, reason='restart required'))

        def event(self, kind, **values):
            self.event_seq += 1
            self.events.publish(String(data=json.dumps({'event':kind,'event_seq':self.event_seq,
                'steady':time.monotonic(),'session':self.gate.session,'epoch':self.gate.epoch,**values})))

        def receive(self, msg):
            ok,reason = self.gate.receive(msg.data,self.get_clock().now().nanoseconds*1e-9,time.monotonic())
            self.event('receive',accepted=ok,reason=reason)
            self.tick()

        def estop(self, msg):
            self.gate.estop_update(msg.data,time.monotonic())
            self.tick()

        def tick(self):
            now = time.monotonic()
            if now >= self.owner_next:
                self.owner_fault |= (self.count_publishers(self.get_parameter('cmd_topic').value)>1 or
                                     self.count_publishers(self.get_parameter('lease_topic').value)>1)
                self.owner_next = now+1.
            if self.owner_fault: self.gate.stop('another_command_publisher')
            v,w = self.gate.command(self.get_clock().now().nanoseconds*1e-9,now)
            msg=Twist();msg.linear.x=v;msg.angular.z=w;self.publisher.publish(msg)
            self.event('command_apply',v=v,omega=w,zero_output_issued=(v==0. and w==0.),reason=self.gate.reason)

        def destroy_node(self):
            self.publisher.publish(Twist())
            super().destroy_node()

    rclpy.init(args=args); node=None
    try:
        node=Adapter();rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None:node.destroy_node()
        rclpy.try_shutdown()
