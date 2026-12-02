"""Experimental scan-time bridge. Scene is not connected to control by default."""
from copy import deepcopy
from collections import deque
import json
import math
import sys
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from obstacle_detector.msg import Obstacles
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from .core import velocity_in_fixed_frame
from .lidar_scene_policy import (scan_clears_point, select_scene_obstacles, scene_visibility_complete,
                                wall_supported_circle_indices, dynamic_supported_static_indices,
                                refine_fragmented_circles, StaticClassifier)
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from scipy.optimize import linear_sum_assignment


def transformed_point(p, tf):
    tr, q = tf.transform.translation, tf.transform.rotation
    x, y, z = p.x, p.y, p.z
    tx, ty, tz = 2*(q.y*z-q.z*y), 2*(q.z*x-q.x*z), 2*(q.x*y-q.y*x)
    result = (x+q.w*tx+q.y*tz-q.z*ty+tr.x,
              y+q.w*ty+q.z*tx-q.x*tz+tr.y,
              z+q.w*tz+q.x*ty-q.y*tx+tr.z)
    if not all(math.isfinite(v) for v in result):
        raise ValueError('nonfinite transformed point')
    return result


def discretize_segments(segments, spacing):
    """Discs enclose each segment between adjacent sample points."""
    if not math.isfinite(spacing) or spacing <= 0:
        raise ValueError('invalid segment spacing')
    points = []
    for segment in segments:
        a = np.array([segment.first_point.x, segment.first_point.y], dtype=float)
        b = np.array([segment.last_point.x, segment.last_point.y], dtype=float)
        if not np.isfinite(a).all() or not np.isfinite(b).all():
            raise ValueError('invalid segment')
        length = float(np.linalg.norm(b-a))
        count = max(1, math.ceil(length/spacing))
        # Adjacent discs still enclose every segment point. Use actual sample
        # spacing, so a 0.15 m chord cannot become two radius-0.5 m obstacles.
        radius = max(length/count/2, 1e-6)
        for t in np.linspace(0., 1., count+1):
            p = a+(b-a)*t
            points.append([float(p[0]), float(p[1]), radius])
    return points


class LidarObstacleBridge(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_bridge')
        self.get_logger().info(f'Experiment lidar source: {Path(__file__).resolve()}')
        defaults = {'fixed_frame': 'world', 'stage2_root': '', 'measurement_std': .15, 'acceleration_std': .05,
                    'sample_period': .1, 'horizon': 20, 'max_observation_age': .3,
                    'max_coast_age': .7, 'max_lost_age': 2.5, 'v_turn_allowance': .5, 'association_gate': .35, 'min_radius': .2,
                    'segment_policy': 'ignore', 'segment_spacing': .25,
                    'roi_radius': 6., 'dynamic_roi_radius': -1., 'static_roi_radius': -1.,
                    'wall_circle_filter': False,
                    'max_dynamic': 4, 'max_static': 12, 'scan_topic': '/jackal/velodyne/scan', 'odom_topic': '/ground_truth/odom', 'odom_velocity_frame': 'world',
                    'static_window': 12, 'static_min_active_frames': 10, 'static_enter_duration': 1.,
                    'static_enter_speed': .07, 'static_exit_speed': .12, 'static_enter_displacement': .08,
                    'static_exit_displacement': .12, 'static_max_gap': .25, 'static_radius_sigma': 2.,
                    'static_zero_speed_test': False}
        for key, value in defaults.items(): self.declare_parameter(key, value)
        p = lambda key: self.get_parameter(key).value
        self.fixed_frame = p('fixed_frame')
        root = Path(p('stage2_root')).resolve()
        if not (root/'prediction/obstacle_predictor.py').is_file():
            raise ValueError('stage2_root must point to the project root')
        sys.path.insert(0, str(root))
        from .lidar_tracks import LidarTracks
        self.tracks = LidarTracks(p('sample_period'), p('horizon'), p('measurement_std'),
                                  p('acceleration_std'), p('max_observation_age'),
                                  p('association_gate'), p('min_radius'), p('max_coast_age'),
                                  max_lost_age=p('max_lost_age'), v_turn_allowance=p('v_turn_allowance'), fixed_frame=self.fixed_frame)
        self.max_age, self.policy, self.spacing = p('max_observation_age'), p('segment_policy'), p('segment_spacing')
        self.roi, self.max_dynamic, self.max_static = p('roi_radius'), p('max_dynamic'), p('max_static')
        self.dynamic_roi = self.roi if p('dynamic_roi_radius') == -1. else p('dynamic_roi_radius')
        self.static_roi = self.roi if p('static_roi_radius') == -1. else p('static_roi_radius')
        self.wall_circle_filter = p('wall_circle_filter')
        if (self.policy not in ('ignore', 'discretize_static') or
                not all(math.isfinite(v) and v > 0 for v in (self.roi, self.dynamic_roi, self.static_roi)) or
                self.max_dynamic < 1 or self.max_static < 1):
            raise ValueError('invalid scene limits or segment policy')
        self.buffer = Buffer(); self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(String, '/sa_srm_mpc/perception/scene', 10)
        self.world_raw = self.create_publisher(Obstacles, '/sa_srm_mpc/perception/world_raw_obstacles', 10)
        self.create_subscription(Obstacles, '/raw_obstacles', self.on_obstacles, 10)
        self.create_subscription(LaserScan, p('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, p('odom_topic'), self.on_odom, qos_profile_sensor_data)
        self.scans = {}
        self.robot_velocity = (0., 0.)
        self.odom_velocity_frame = p('odom_velocity_frame')
        if self.odom_velocity_frame not in ('world', 'child'): raise ValueError('invalid odom velocity frame')
        self.classifier = StaticClassifier(window=p('static_window'), min_active_frames=p('static_min_active_frames'),
            enter_duration=p('static_enter_duration'), speed=p('static_enter_speed'),
            exit_speed=p('static_exit_speed'), displacement=p('static_enter_displacement'),
            exit_displacement=p('static_exit_displacement'), max_gap=p('static_max_gap'),
            radius_sigma=p('static_radius_sigma'), zero_speed_test=p('static_zero_speed_test'))
        self.create_subscription(Obstacles, '/tracked_obstacles', self.on_upstream, 10)
        self.pending = deque(); self.last_ros = None; self.last_receipt = time.monotonic()
        self.latest_upstream = None
        self.stream_fault = False
        self.counts = {'queue_overflow': 0, 'tf_timeout': 0, 'clock_reset': 0}
        self.create_timer(.01, self.process_pending, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def invalid(self, stamp, reason):
        scene = {'frame': self.fixed_frame, 'stamp': stamp, 'valid_until': stamp,
                 'stamp_basis': 'lidar_scan', 'valid': False, 'obstacles': [],
                 'static_obstacles': [], 'visibility_complete': False, 'reason': reason,
                 'diagnostics': dict(self.counts)}
        self.publisher.publish(String(data=json.dumps(scene, allow_nan=False)))

    def on_scan(self, msg):
        key = Time.from_msg(msg.header.stamp).nanoseconds
        self.scans[key] = msg
        if len(self.scans)>30:
            self.scans.pop(next(iter(self.scans)))

    def on_odom(self, msg):
        if msg.header.frame_id != self.fixed_frame:
            self.robot_velocity = (0., 0.)
            return
        q, v = msg.pose.pose.orientation, msg.twist.twist.linear
        try:
            self.robot_velocity = velocity_in_fixed_frame(v.x, v.y, q.x, q.y, q.z, q.w,
                                                         self.odom_velocity_frame)
        except ValueError:
            self.robot_velocity = (0., 0.)

    def on_upstream(self, msg):
        # Tracker republishes at timer time; this timestamp is diagnostic only.
        self.latest_upstream = (msg, time.monotonic())

    def on_obstacles(self, msg):
        self.last_receipt = time.monotonic()
        self.stream_fault = False
        if len(self.pending) >= 10:
            self.pending.popleft(); self.counts['queue_overflow'] += 1
            self.invalid(self.get_clock().now().nanoseconds*1e-9, 'queue_overflow')
        self.pending.append((msg, self.last_receipt))

    def process_pending(self):
        now = self.get_clock().now().nanoseconds*1e-9
        if self.last_ros is not None and now < self.last_ros - 1e-6:
            self.pending.clear(); self.tracks.reset(); self.classifier.reset(); self.scans.clear(); self.counts['clock_reset'] += 1
            self.invalid(now, 'clock_reset'); self.last_ros = now; return
        self.last_ros = now
        if not self.pending:
            if time.monotonic()-self.last_receipt >= self.max_age and not self.stream_fault:
                self.invalid(now, 'source_timeout'); self.stream_fault = True
            return
        msg, received = self.pending[0]
        stamp = Time.from_msg(msg.header.stamp); sec = stamp.nanoseconds*1e-9
        try:
            if sec <= 0 or now-sec >= self.max_age or time.monotonic()-received >= self.max_age or not msg.header.frame_id:
                self.counts['tf_timeout'] += 1
                raise ValueError('source or TF timeout')
            if now < sec: return
            try: tf = self.buffer.lookup_transform(self.fixed_frame, msg.header.frame_id, stamp, timeout=Duration(seconds=0.))
            except TransformException: return
            world = deepcopy(msg); world.header.frame_id = self.fixed_frame
            for c in world.circles:
                c.center.x, c.center.y, c.center.z = transformed_point(c.center, tf)
                if not all(math.isfinite(v) and v > 0 for v in (c.radius, c.true_radius)):
                    raise ValueError('invalid radius')
            for s in world.segments:
                for p in (s.first_point, s.last_point): p.x, p.y, p.z = transformed_point(p, tf)
            self.world_raw.publish(world)
            tr = tf.transform.translation
            circles = [(c.center.x, c.center.y, max(c.radius, c.true_radius)) for c in world.circles]
            # true_radius is obstacle_detector's un-enlarged fitted radius,
            # not simulator truth. Preserve that extractor-supplied padding.
            enlargements = [max(0., c.radius-c.true_radius) for c in world.circles]
            wall_circles=[]
            if self.wall_circle_filter:
                segments=[((s.first_point.x,s.first_point.y),(s.last_point.x,s.last_point.y)) for s in world.segments]
                supported=set(wall_supported_circle_indices(circles,segments,(tr.x,tr.y)))
                wall_circles=[list(c) for i,c in enumerate(circles) if i in supported]
                enlargements=[v for i,v in enumerate(enlargements) if i not in supported]
                circles=[c for i,c in enumerate(circles) if i not in supported]
            segment_points = [((s.first_point.x, s.first_point.y), (s.last_point.x, s.last_point.y)) for s in world.segments]
            circles = refine_fragmented_circles(circles, segment_points, enlargements, self.tracks.min_radius)
            upstream_ids = [None] * len(circles)
            # Upstream's timer stamp is not an observation stamp. It is used
            # only to reject obviously old ID hints; KF updates use raw scan time.
            if self.latest_upstream and time.monotonic()-self.latest_upstream[1] < self.max_age:
                upstream = self.latest_upstream[0]
                upstream_stamp = Time.from_msg(upstream.header.stamp).nanoseconds*1e-9
                if upstream.header.frame_id == self.fixed_frame and 0 <= sec-upstream_stamp < self.max_age and circles and upstream.circles:
                    cost = np.array([[math.hypot(c[0]-u.center.x, c[1]-u.center.y)
                                      for u in upstream.circles] for c in circles])
                    for i, j in zip(*linear_sum_assignment(cost)):
                        if cost[i, j] <= self.tracks.gate:
                            upstream_ids[i] = int(upstream.circles[j].uid)
            scan = self.scans.get(stamp.nanoseconds)
            clear = (lambda point: scan_clears_point(scan, point, tf)) if scan is not None and scan.header.frame_id == msg.header.frame_id else None
            scene = self.tracks.update(sec, circles, upstream_ids, (tr.x, tr.y), self.dynamic_roi, clear)
            distance = lambda xy: math.hypot(xy[0]-tr.x, xy[1]-tr.y)
            dynamic, classified_static = self.classifier.update(scene['obstacles'])
            dynamic_ids = {o['id'] for o in dynamic}
            scene['static_track_estimates'] = [o for o in scene['obstacles'] if o['id'] not in dynamic_ids]
            duplicate_circles, duplicate_segments = dynamic_supported_static_indices(
                wall_circles, segment_points, dynamic, sec)
            duplicate_circles, duplicate_segments = set(duplicate_circles), set(duplicate_segments)
            static = discretize_segments([s for i, s in enumerate(world.segments) if i not in duplicate_segments],
                                         self.spacing) if self.policy == 'discretize_static' else []
            static.extend(c for i, c in enumerate(wall_circles) if i not in duplicate_circles)
            # Independently classified stationary tracks are never erased.
            static.extend(classified_static)
            q = tf.transform.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            scene['obstacles'], scene['static_obstacles'], truncated = select_scene_obstacles(
                dynamic, static, (tr.x,tr.y), self.robot_velocity, (math.cos(yaw),math.sin(yaw)),
                self.dynamic_roi, self.max_dynamic, self.max_static, static_roi_radius=self.static_roi)
            scene['visibility_complete'] = scene_visibility_complete(
                scene['visibility_complete'], dynamic, truncated, self.policy == 'ignore' and bool(world.segments))
            scene['diagnostics'] = {**self.counts, 'segment_count': len(world.segments),
                                    'segment_policy': self.policy, 'truncated': truncated,
                                    'static_candidates': len(static),
                                    'wall_supported_circles': len(wall_circles),
                                    'dynamic_duplicate_static_circles': len(duplicate_circles),
                                    'dynamic_duplicate_segments': len(duplicate_segments),
                                    'dynamic_roi_radius': self.dynamic_roi, 'static_roi_radius': self.static_roi,
                                    'circle_observations_outside_dynamic_roi': sum(distance(c)>self.dynamic_roi for c in circles),
                                    'static_roi_omitted': sum(distance(s) > self.static_roi for s in static),
                                    'static_capacity_omitted': max(0, sum(distance(s) <= self.static_roi for s in static)-self.max_static),
                                    'dynamic_roi_omitted': sum(distance(o['mean']) > self.dynamic_roi for o in dynamic),
                                    'dynamic_capacity_omitted': max(0, sum(distance(o['mean']) <= self.dynamic_roi for o in dynamic)-self.max_dynamic),
                                    'coasting_count': sum(o.get('status') == 'coasting' for o in dynamic),
                                    'upstream_tracker_received': bool(self.latest_upstream and time.monotonic()-self.latest_upstream[1] < self.max_age)}
        except (ValueError, ArithmeticError, TypeError) as exc:
            self.pending.popleft(); self.invalid(sec, str(exc)); return
        self.pending.popleft()
        self.publisher.publish(String(data=json.dumps(scene, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args); node = None
    try:
        node = LidarObstacleBridge(); rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if node is not None: node.destroy_node()
        rclpy.try_shutdown()
