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
from nav_msgs.msg import Odometry
from gazebo_msgs.msg import ModelStates
from std_msgs.msg import Float64MultiArray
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
        self.subs.append(self.create_subscription(Odometry, '/ground_truth/odom', self.odometry, 100))
        self.subs.append(self.create_subscription(ModelStates, '/gazebo/model_states', self.models, 100))
        self.subs.append(self.create_subscription(Float64MultiArray, '/sa_srm_mpc/leased_cmd', self.command, 100))
        self.create_timer(.01, self.flush)

    def write(self, value):
        self.out.write(json.dumps(value, allow_nan=False)+'\n')

    def truth(self, msg, name):
        p = msg.pose.position
        self.write({'type': 'truth', 'id': name, 'stamp': Time.from_msg(msg.header.stamp).nanoseconds*1e-9,
                    'frame': msg.header.frame_id, 'position': [p.x, p.y]})

    def odometry(self, msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation; v=msg.twist.twist.linear
        self.write({'type':'odom', 'stamp':Time.from_msg(msg.header.stamp).nanoseconds*1e-9,
                    'position':[p.x,p.y], 'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                    'velocity':[v.x,v.y]})

    def models(self, msg):
        if 'r3_static' not in msg.name: return
        p=msg.pose[msg.name.index('r3_static')].position
        self.write({'type':'truth', 'id':'r3_static','stamp':self.get_clock().now().nanoseconds*1e-9,
                    'frame':'world','position':[p.x,p.y], 'stamp_basis':'clock_at_model_states_receipt'})

    def command(self, msg):
        self.write({'type':'lease', 'stamp':self.get_clock().now().nanoseconds*1e-9,'data':list(msg.data)})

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
        def world_point(p):
            x, y, z = p.x, p.y, p.z
            tx, ty, tz = 2*(q.y*z-q.z*y), 2*(q.z*x-q.x*z), 2*(q.x*y-q.y*x)
            return (x+q.w*tx+q.y*tz-q.z*ty+tr.x,
                    y+q.w*ty+q.z*tx-q.x*tz+tr.y)
        circles = []
        for c in msg.circles:
            cx, cy = world_point(c.center)
            if all(math.isfinite(v) for v in (cx, cy, c.radius, c.true_radius)):
                circles.append([cx, cy, c.radius, c.true_radius])
        self.write({'type': 'raw', 'stamp': stamp.nanoseconds*1e-9,
                    'circles': circles, 'segments': len(msg.segments),
                    'segment_endpoints': [[world_point(segment.first_point), world_point(segment.last_point)]
                                          for segment in msg.segments],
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
