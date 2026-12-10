"""Exercise the Gazebo boundary without ever enabling wheel motion."""
import json
import math
import time
from pathlib import Path
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray, String
from nav_msgs.msg import Odometry
from std_srvs.srv import Empty
from sa_srm_mpc_ros.experiment_process import BoundaryAudit


class Probe(Node):
    def __init__(self, output):
        super().__init__('lease_dry_run_probe')
        self.out = open(output, 'w', buffering=1)
        self.events = []
        self.last_event_seq = None
        self.audit = BoundaryAudit()
        self.clock = None
        self.max_speed = 0.0
        self.create_subscription(Clock, '/clock', self.on_clock,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(String, '/sa_srm_mpc/lease_events', self.on_event,
                                 QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/sa_srm_mpc/leased_cmd', 10)
        self._lease_test_clients = {name: self.create_client(Empty, name) for name in
                         ('/pause_physics', '/unpause_physics', '/reset_simulation')}

    def on_clock(self, msg):
        self.clock = msg.clock.sec + msg.clock.nanosec * 1e-9

    def on_odom(self, msg):
        v = msg.twist.twist.linear
        self.max_speed = max(self.max_speed, math.hypot(v.x, v.y))

    def on_event(self, msg):
        event = json.loads(msg.data)
        assert self.audit.observe(event) is None, 'boundary audit failed'
        if self.last_event_seq is not None and event['event_seq'] != self.last_event_seq + 1:
            raise AssertionError('missing or reordered boundary observation')
        self.last_event_seq = event['event_seq']
        event['observer_steady'] = time.monotonic()
        self.events.append(event)
        self.out.write(json.dumps(event) + '\n')
        if event['wheel_enabled'] or not event['dry_run']:
            raise AssertionError('unexpected wheel enable')
        if event['zero_joint_targets_issued'] and not event['zero_joint_targets_accepted']:
            raise AssertionError('Gazebo rejected a zero joint target')
        if event['event'] == 'boundary_transition' and event['reason'] == 'expired':
            assert event['sim'] < event['expires'], 'expiry was not guarded before the next step'

    def wait(self, predicate, timeout=8):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError('timed out waiting for boundary evidence')

    def send(self, seq, plan, age, v, session=23123, epoch=1, transport_age=0.):
        self.wait(lambda: self.clock is not None)
        t = self.clock
        stamp = t - age
        msg = Float64MultiArray()
        msg.data = [float(session), float(epoch), 1., float(plan), float(seq),
                    stamp, stamp + 0.1, v, 0., t, time.monotonic() - transport_age]
        self.pub.publish(msg)

    def received(self, seq, reason):
        return any(e['event'] == 'receive' and e['seq'] == seq and e['reason'] == reason
                   for e in self.events)

    def service(self, name):
        client = self._lease_test_clients[name]
        assert client.wait_for_service(timeout_sec=5), name
        future = client.call_async(Empty.Request())
        self.wait(future.done)
        assert future.result() is not None

    def run(self):
        self.wait(lambda: self.clock is not None and self.pub.get_subscription_count() == 1)
        self.send(1, 0, 0., 0.)
        self.wait(lambda: self.received(1, 'session_zero'))
        self.send(2, 1, .015, .1)
        self.wait(lambda: self.received(2, 'accepted'))
        self.wait(lambda: any(e['event'] == 'wheel_apply' and e['seq'] == 2 and
                              e['gate_active'] and e['zero_joint_targets_issued'] for e in self.events))
        self.wait(lambda: any(e['event'] == 'boundary_transition' and e['seq'] == 2 and
                              e['reason'] == 'expired' for e in self.events))
        self.send(3, 2, .2, .1)
        self.wait(lambda: self.received(3, 'expired_or_invalid_time'))
        self.send(4, 3, .015, .1)
        self.wait(lambda: self.received(4, 'accepted'))
        self.send(5, 0, 0., 0.)
        self.wait(lambda: self.received(5, 'zero'))
        self.send(4, 3, .015, .1)
        self.wait(lambda: self.received(4, 'old_sequence'))
        self.send(6, 4, .015, .1, transport_age=.2)
        self.wait(lambda: self.received(6, 'expired_or_invalid_time'))
        self.send(1, 0, 0., 0., session=23124)
        self.wait(lambda: any(e['event'] == 'receive' and e['session'] == 23124 and
                              e['reason'] == 'session_zero' for e in self.events))
        self.send(6, 0, 0., 0., session=23123)
        self.wait(lambda: self.received(6, 'retired_session'))
        # Pause while a lease is live: on resume the steady-time gap must
        # invalidate it before the next wheel-target application.
        self.send(2, 1, .015, .1, session=23124)
        self.wait(lambda: any(e['event'] == 'receive' and e['session'] == 23124 and
                              e['seq'] == 2 and e['reason'] == 'accepted' for e in self.events))
        self.wait(lambda: any(e['event'] == 'boundary_transition' and e['session'] == 23124 and
                              e['seq'] == 2 and e['reason'] == 'active' for e in self.events))
        self.service('/pause_physics')
        time.sleep(.3)
        self.service('/unpause_physics')
        self.wait(lambda: any(e['event'] == 'boundary_transition' and e['session'] == 23124 and
                              e['seq'] == 2 and e['reason'] == 'clock_reset_or_pause' for e in self.events))
        self.send(3, 0, 0., 0., session=23124, epoch=2)
        self.wait(lambda: self.received(3, 'zero'))
        self.send(4, 2, .015, .1, session=23124, epoch=2)
        self.wait(lambda: any(e['event'] == 'receive' and e['session'] == 23124 and
                              e['seq'] == 4 and e['reason'] == 'accepted' for e in self.events))
        self.wait(lambda: any(e['event'] == 'boundary_transition' and e['session'] == 23124 and
                              e['seq'] == 4 and e['reason'] == 'active' for e in self.events))
        self.service('/reset_simulation')
        self.wait(lambda: any(e['event'] == 'boundary_transition' and e['session'] == 23124 and
                              e['seq'] == 4 and not e['gate_active'] for e in self.events))
        self.wait(lambda: any(e['event'] == 'wheel_apply' and e['zero_joint_targets_issued'] for e in self.events))
        self.out.write(json.dumps({'result': 'PASS', 'events': len(self.events),
                                   'max_odom_speed_mps': self.max_speed}) + '\n')
        print(f'PASS events={len(self.events)} max_odom_speed_mps={self.max_speed:.6f}')


def main():
    rclpy.init()
    probe = Probe(Path(sys.argv[1]))
    try:
        probe.run()
    finally:
        probe.out.close()
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
