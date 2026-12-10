"""Read-only comparison of stamped Gazebo observations and ModelStates."""
import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.msg import ModelStates


class Probe(Node):
    def __init__(self, names, path):
        super().__init__('stamped_observation_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.stream = Path(path).open('x', buffering=1)
        self.names = names
        self.subs = [self.create_subscription(PoseStamped, '/sa_srm_mpc/observations/'+name,
            lambda msg, name=name: self.stamped(name, msg), 100) for name in names]
        self.subs.append(self.create_subscription(ModelStates, '/gazebo/model_states', self.legacy, 100))

    def write(self, value):
        self.stream.write(json.dumps({'received_steady': time.monotonic(),
            'receipt_clock': self.get_clock().now().nanoseconds*1e-9, **value})+'\n')

    def stamped(self, name, msg):
        self.write({'kind': 'stamped', 'id': name,
            'source_stamp': msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
            'frame': msg.header.frame_id, 'x': msg.pose.position.x, 'y': msg.pose.position.y})

    def legacy(self, msg):
        for name in self.names:
            if name in msg.name:
                p = msg.pose[msg.name.index(name)].position
                self.write({'kind': 'legacy', 'id': name, 'x': p.x, 'y': p.y})

    def destroy_node(self):
        self.stream.close()
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--names', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=25.)
    args = parser.parse_args()
    rclpy.init()
    node = Probe(args.names.split(','), args.output)
    try:
        deadline = time.monotonic()+args.seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__': main()
