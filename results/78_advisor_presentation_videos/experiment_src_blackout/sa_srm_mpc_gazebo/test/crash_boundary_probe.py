"""Kill a leased-command process and observe the Gazebo execution boundary."""
import json
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray, String
from sa_srm_mpc_ros.experiment_process import BoundaryAudit


BEST = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)


class Sender(Node):
    def __init__(self, session):
        super().__init__('lease_crash_sender')
        self.session = session
        self.now = None
        self.pub = self.create_publisher(Float64MultiArray, '/sa_srm_mpc/leased_cmd', 1)
        self.create_subscription(Clock, '/clock', self.clock, BEST)

    def clock(self, msg):
        self.now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def send(self, seq, v):
        stamp = self.now - .01
        msg = Float64MultiArray()
        msg.data = [float(self.session), 1., 1., float(seq - 1), float(seq),
                    stamp, stamp + .1, v, 0., self.now, time.monotonic()]
        self.pub.publish(msg)


class Observer(Node):
    def __init__(self, output):
        super().__init__('lease_crash_observer')
        self.events = []
        self.last_event_seq = None
        self.audit = BoundaryAudit()
        self.out = open(output, 'w', buffering=1)
        self.create_subscription(String, '/sa_srm_mpc/lease_events', self.event, BEST)

    def event(self, msg):
        e = json.loads(msg.data)
        assert self.audit.observe(e) is None, 'boundary audit failed'
        if self.last_event_seq is not None and e['event_seq'] != self.last_event_seq + 1:
            raise AssertionError('missing or reordered boundary observation')
        self.last_event_seq = e['event_seq']
        e['observer_steady'] = time.monotonic()
        self.events.append(e)
        self.out.write(json.dumps(e) + '\n')
        assert e['dry_run'] and not e['wheel_enabled']
        assert not e['zero_joint_targets_issued'] or e['zero_joint_targets_accepted']
        if e['event'] == 'boundary_transition' and e['reason'] == 'expired':
            assert e['sim'] < e['expires'], 'expiry was not guarded before the next step'

    def wait(self, condition, seconds=8):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.005)
            if condition():
                return
        raise AssertionError('missing execution boundary event')


def child(session):
    rclpy.init()
    node = Sender(session)
    until = time.monotonic() + 10
    while (node.now is None or node.pub.get_subscription_count() != 1) and time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.01)
    assert node.now is not None and node.pub.get_subscription_count() == 1
    node.send(1, 0.)
    end = time.monotonic() + .04
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.005)
    node.send(2, .1)
    while True:
        rclpy.spin_once(node, timeout_sec=.01)


def main():
    if sys.argv[1] == '--child':
        child(int(sys.argv[2]))
        return
    rclpy.init()
    node = Observer(sys.argv[1])
    process = None
    try:
        for session in (76541, 76542):
            process = subprocess.Popen([sys.executable, __file__, '--child', str(session)])
            node.wait(lambda: any(e['event'] == 'receive' and e['reason'] == 'accepted' and
                                  e['session'] == session for e in node.events))
            os.kill(process.pid, signal.SIGKILL)
            process.wait(timeout=3)
            node.out.write(json.dumps({'event': 'sender_killed', 'session': session,
                                       'steady': time.monotonic(), 'exit': process.returncode}) + '\n')
            node.wait(lambda: any(e['event'] == 'boundary_transition' and e['session'] == session and
                                  e['reason'] == 'expired' and e['zero_joint_targets_issued'] for e in node.events))
        node.out.write(json.dumps({'result': 'PASS', 'crashes': 2}) + '\n')
        print('PASS: two sender crashes, two boundary expiries, safe session restart')
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait()
        node.out.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
