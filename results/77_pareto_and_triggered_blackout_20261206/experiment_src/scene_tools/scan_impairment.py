#!/usr/bin/env python3
"""Inject physical range noise before extraction, preserving acquisition stamps."""
import argparse
import json
from pathlib import Path
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sa_srm_mpc_ros.scan_impairment import ScanImpairment


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input', required=True); p.add_argument('--output', required=True)
    p.add_argument('--noise-std', type=float, default=0.); p.add_argument('--delay', type=float, default=0.)
    p.add_argument('--seed', type=int, default=1)
    args, ros_args = p.parse_known_args()
    if args.input == args.output: p.error('input and output topics must differ')
    channel = ScanImpairment(args.noise_std, args.delay, args.seed)
    rclpy.init(args=ros_args)
    node = Node('validation_scan_impairment')
    pub = node.create_publisher(LaserScan, args.output, 10)  # extractor requests reliable delivery
    counts = {'received': 0, 'published': 0, 'delivery_age_min_s': None, 'delivery_age_max_s': 0.}
    def receive(msg):
        counts['received'] += 1
        channel.receive(msg, node.get_clock().now().nanoseconds*1e-9)
    def flush():
        now = node.get_clock().now().nanoseconds*1e-9
        for msg in channel.ready(now):
            age = now-(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9)
            counts['delivery_age_min_s'] = age if counts['delivery_age_min_s'] is None else min(age, counts['delivery_age_min_s'])
            counts['delivery_age_max_s'] = max(age, counts['delivery_age_max_s'])
            counts['published'] += 1
            pub.publish(msg)
    sub = node.create_subscription(LaserScan, args.input, receive, qos_profile_sensor_data)
    timer = node.create_timer(.005, flush)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        print('SCAN_IMPAIRMENT '+json.dumps({**vars(args), **counts, 'dropped':channel.dropped}), flush=True)
        node.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__': main()
