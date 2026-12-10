"""Observe a real shadow controller and dry-run driver; never publish commands."""
import json
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from sa_srm_mpc_ros.experiment_process import BoundaryAudit


class Observer(Node):
    def __init__(self, path):
        super().__init__('shadow_boundary_observer')
        self.out = open(path, 'w', buffering=1)
        self.commands = 0
        self.zeros_at_boundary = 0
        self.handshake = False
        self.last_event_seq = None
        self.audit = BoundaryAudit()
        self.create_subscription(Twist, '/jackal/cmd_vel', self.command, 10)
        self.create_subscription(String, '/sa_srm_mpc/lease_events', self.event,
                                 QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))

    def command(self, msg):
        assert msg.linear.x == 0. and msg.angular.z == 0., 'nonzero shadow Twist'
        self.commands += 1

    def event(self, msg):
        data = json.loads(msg.data)
        assert self.audit.observe(data) is None, 'boundary audit failed'
        if self.last_event_seq is not None and data['event_seq'] != self.last_event_seq + 1:
            raise AssertionError('missing or reordered boundary observation')
        self.last_event_seq = data['event_seq']
        data['observer_steady'] = time.monotonic()
        self.out.write(json.dumps(data) + '\n')
        assert data['dry_run'] and not data['wheel_enabled'], 'wheel enable'
        assert not data['zero_joint_targets_issued'] or data['zero_joint_targets_accepted'], 'zero target rejected'
        self.handshake |= data['event'] == 'receive' and data['reason'] == 'session_zero'
        self.zeros_at_boundary += bool(data['event'] == 'wheel_apply' and data['zero_joint_targets_issued'])


def main():
    rclpy.init()
    node = Observer(Path(sys.argv[1]))
    try:
        until = time.monotonic() + 10.
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.02)
        owners = node.count_publishers('/jackal/cmd_vel')
        lease_owners = node.count_publishers('/sa_srm_mpc/leased_cmd')
        assert owners == 1 and lease_owners == 1, (owners, lease_owners)
        assert node.commands > 40 and node.handshake and node.zeros_at_boundary > 40, (
            node.commands, node.handshake, node.zeros_at_boundary)
        result = {'result': 'PASS', 'zero_twists': node.commands, 'boundary_zeros': node.zeros_at_boundary,
                  'twist_publishers': owners, 'lease_publishers': lease_owners}
        node.out.write(json.dumps(result) + '\n')
        print(json.dumps(result))
    finally:
        node.out.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
