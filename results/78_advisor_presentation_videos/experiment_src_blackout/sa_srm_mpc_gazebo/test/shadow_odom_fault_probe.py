"""Stop relaying real Gazebo odometry while observing the dry-run boundary."""
import json
from pathlib import Path
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from shadow_fault_probe import Observer


class OdomObserver(Observer):
    def __init__(self, output):
        super().__init__(output)
        self.relaying = True
        self.count = 0
        self.relay_pub = self.create_publisher(Odometry, '/sa_srm_mpc/test_odom', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.odom, 10)

    def odom(self, msg):
        self.count += 1
        if self.relaying:
            self.relay_pub.publish(msg)


def main():
    trace_path = Path(sys.argv[1])
    rclpy.init()
    node = OdomObserver(sys.argv[2])
    try:
        def accepted():
            if not trace_path.exists():
                return False
            return any('"event": "result"' in s and '"accepted": true' in s
                       for s in trace_path.read_text().splitlines())
        node.wait(lambda: node.count > 10 and node.twists > 10 and accepted(), seconds=12)
        before = node.zeros
        trace_offset = trace_path.stat().st_size
        node.relaying = False
        node.out.write(json.dumps({'event': 'odometry_relay_stopped', 'steady': time.monotonic()}) + '\n')
        node.wait(lambda: b'state stale' in trace_path.read_bytes()[trace_offset:], seconds=5)
        node.wait(lambda: node.zeros > before + 30, seconds=5)
        node.out.write(json.dumps({'result': 'PASS', 'zero_targets_after_odom_loss': node.zeros - before,
                                   'ground_truth_messages': node.count}) + '\n')
        print('PASS: relay odometry loss detected, dry-run boundary stayed zero')
    finally:
        node.out.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
