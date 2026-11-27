#!/usr/bin/env python3
"""Record source-stamped Gazebo positions and lidar observations for offline evaluation."""
import argparse
from collections import deque
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from obstacle_detector.msg import Obstacles
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException


class Recorder(Node):
    def __init__(self, filename, names):
        super().__init__('lidar_evaluation_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out = open(filename, 'w', buffering=1)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.queue = deque()
        self.subs = [self.create_subscription(PoseStamped, '/sa_srm_mpc/observations/'+name,
                      lambda msg, name=name: self.truth(msg, name), 100) for name in names]
        self.subs.append(self.create_subscription(Obstacles, '/raw_obstacles', self.raw, 30))
        self.subs.append(self.create_subscription(String, '/sa_srm_mpc/perception/scene', self.scene, 30))
        self.create_timer(.01, self.flush)

    def write(self, value):
        self.out.write(json.dumps(value, allow_nan=False)+'\n')

    def truth(self, msg, name):
        p = msg.pose.position
        self.write({'type': 'truth', 'id': name, 'stamp': Time.from_msg(msg.header.stamp).nanoseconds*1e-9,
                    'frame': msg.header.frame_id, 'position': [p.x, p.y]})

    def raw(self, msg):
        self.queue.append((msg, time.monotonic()))

    def flush(self):
        if not self.queue:
            return
        msg, receipt = self.queue[0]
        stamp = Time.from_msg(msg.header.stamp)
        try:
            tf = self.buffer.lookup_transform('world', msg.header.frame_id, stamp, timeout=Duration(seconds=0.))
        except TransformException:
            if time.monotonic()-receipt < .5:
                return
            self.queue.popleft()
            self.write({'type': 'raw_tf_failure', 'stamp': stamp.nanoseconds*1e-9})
            return
        self.queue.popleft()
        tr, q = tf.transform.translation, tf.transform.rotation
        circles = []
        for c in msg.circles:
            x, y, z = c.center.x, c.center.y, c.center.z
            tx, ty, tz = 2*(q.y*z-q.z*y), 2*(q.z*x-q.x*z), 2*(q.x*y-q.y*x)
            cx, cy = x+q.w*tx+q.y*tz-q.z*ty+tr.x, y+q.w*ty+q.z*tx-q.x*tz+tr.y
            if all(math.isfinite(v) for v in (cx, cy, c.radius, c.true_radius)):
                circles.append([cx, cy, c.radius, c.true_radius])
        self.write({'type': 'raw', 'stamp': stamp.nanoseconds*1e-9,
                    'circles': circles, 'segments': len(msg.segments),
                    'sensor_world': [tr.x, tr.y]})

    def scene(self, msg):
        try:
            value = json.loads(msg.data)
            self.write({'type': 'scene', **value})
        except (ValueError, TypeError):
            self.write({'type': 'scene_parse_error'})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--names', nargs='+', default=['r3_a'])
    parser.add_argument('--seconds', type=float, default=30.)
    args = parser.parse_args()
    rclpy.init()
    node = Recorder(args.output, args.names)
    end = time.monotonic()+args.seconds
    try:
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.out.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
