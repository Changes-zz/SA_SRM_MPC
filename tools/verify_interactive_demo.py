"""Observe a running isolated R3 demo and send one additional simulated goal."""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray, String
from collections import Counter


class DemoObserver(Node):
    def __init__(self, output, second_goal, initial_goal=(4., 0.), single_goal=False, static=None, dual=False):
        super().__init__('r3_demo_verifier')
        self.output, self.second_goal = output, second_goal
        self.goal = self.initial_goal = initial_goal
        self.single_goal, self.static = single_goal, static
        self.phase = 0
        self.rows, self.obstacle = [], None
        self.obstacle_b = None
        self.obstacle_separations = []
        self.last_goal_publish = 0.
        self.first_arrival = self.second_arrival = None
        self.abort_reason = None
        self.lease_events = Counter()
        self.wheel_enabled = 0
        self.nonzero_commands = 0
        self.publisher = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.odom, 100)
        self.create_subscription(Float64MultiArray, '/sa_srm_mpc/leased_cmd', self.command, 100)
        self.create_subscription(String, '/sa_srm_mpc/lease_events', self.lease,
                                 QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(PoseStamped, '/sa_srm_mpc/observations/r3_a', self.observation, 100)
        if dual:
            self.create_subscription(PoseStamped, '/sa_srm_mpc/observations/r3_b', self.observation_b, 100)

    def observation(self, msg):
        self.obstacle = (msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
                         msg.pose.position.x, msg.pose.position.y)

    def observation_b(self, msg):
        self.obstacle_b = (msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9,
                           msg.pose.position.x, msg.pose.position.y)

    def command(self, msg):
        if len(msg.data) >= 9 and (msg.data[7] != 0. or msg.data[8] != 0.):
            self.nonzero_commands += 1

    def lease(self, msg):
        try:
            event = json.loads(msg.data)
            self.lease_events[f"{event.get('event')}:{event.get('reason')}"] += 1
            self.wheel_enabled += bool(event.get('wheel_enabled'))
        except (ValueError, TypeError):
            self.lease_events['invalid'] += 1

    def odom(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        distance = math.hypot(p.x-self.goal[0], p.y-self.goal[1])
        obs = self.obstacle or (float('nan'), float('nan'), float('nan'))
        obs_b = self.obstacle_b or (float('nan'), float('nan'), float('nan'))
        if self.static and self.obstacle:
            self.obstacle_separations.append(math.hypot(obs[1]-self.static[0], obs[2]-self.static[1]))
        elif self.obstacle and self.obstacle_b:
            self.obstacle_separations.append(math.hypot(obs[1]-obs_b[1], obs[2]-obs_b[2]))
        self.rows.append((stamp, p.x, p.y, speed, self.phase, *obs,
                          math.hypot(p.x-obs[1], p.y-obs[2]), *obs_b,
                          math.hypot(p.x-obs_b[1], p.y-obs_b[2])))
        # Independent sampled-center stop envelope, not a contact sensor.
        if any(math.isfinite(d) and d < .5 for d in (self.rows[-1][8], self.rows[-1][12])):
            self.abort_reason = 'robot_dynamic_center_below_0.5m'
            self.phase = 3
            return
        if self.static and math.hypot(p.x-self.static[0], p.y-self.static[1]) < .3 + self.static[2]:
            self.abort_reason = 'robot_static_center_below_combined_radius'
            self.phase = 3
            return
        if self.phase == 0 and distance <= .10 and speed <= .05:
            self.first_arrival = stamp
            if self.single_goal:
                self.phase = 2
            else:
                self.goal = self.second_goal
                self.phase = 1
        elif self.phase == 1 and distance <= .10 and speed <= .05:
            self.second_arrival = stamp
            self.phase = 2

    def tick(self):
        if self.phase == 1 and time.monotonic()-self.last_goal_publish >= .5:
            # Publish repeatedly until the goal request is very likely received;
            # the caller stops repetitions after the first period to avoid reset.
            msg = PoseStamped()
            msg.header.frame_id = 'world'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = self.second_goal
            msg.pose.orientation.w = 1.
            self.publisher.publish(msg)
            self.last_goal_publish = time.monotonic()
            self.phase = 11
        if self.phase == 11:
            self.phase = 1
            self.last_goal_publish = float('inf')

    def save(self):
        self.output.mkdir(parents=True, exist_ok=True)
        with (self.output/'trajectory.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['stamp', 'x', 'y', 'speed', 'phase', 'obstacle_stamp', 'obstacle_x', 'obstacle_y', 'center_distance',
                             'obstacle_b_stamp', 'obstacle_b_x', 'obstacle_b_y', 'center_distance_b'])
            writer.writerows(self.rows)
        finite = [row[8] for row in self.rows if math.isfinite(row[8])]
        finite_b = [row[12] for row in self.rows if math.isfinite(row[12])]
        static_distance = ([math.hypot(row[1]-self.static[0], row[2]-self.static[1]) for row in self.rows]
                           if self.static else [])
        summary = {'first_goal': self.initial_goal, 'second_goal': None if self.single_goal else self.second_goal,
                   'first_arrival_stamp': self.first_arrival, 'second_arrival_stamp': self.second_arrival,
                   'min_sampled_center_distance': min(finite) if finite else None,
                   'min_sampled_center_distance_b': min(finite_b) if finite_b else None,
                   'min_static_center_distance': min(static_distance) if static_distance else None,
                   'min_obstacle_pair_center_distance': min(self.obstacle_separations) if self.obstacle_separations else None,
                   'abort_reason': self.abort_reason,
                   'nonzero_commands': self.nonzero_commands, 'wheel_enabled_events': self.wheel_enabled,
                   'lease_events': dict(self.lease_events),
                   'samples': len(self.rows)}
        (self.output/'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
        print(json.dumps(summary), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--seconds', type=float, default=180.)
    parser.add_argument('--goal', type=float, nargs=2, default=[3., -1.])
    parser.add_argument('--initial-goal', type=float, nargs=2, default=[4., 0.])
    parser.add_argument('--single-goal', action='store_true')
    parser.add_argument('--static', type=float, nargs=3)
    parser.add_argument('--dual', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = DemoObserver(Path(args.output), tuple(args.goal), tuple(args.initial_goal), args.single_goal, args.static, args.dual)
    deadline = time.monotonic()+args.seconds
    try:
        while rclpy.ok() and node.phase not in (2, 3) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            node.tick()
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
