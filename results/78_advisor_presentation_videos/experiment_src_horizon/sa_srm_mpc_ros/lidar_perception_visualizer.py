"""Read-only lidar scene display. Publishes only RViz MarkerArray messages."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from obstacle_detector.msg import Obstacles
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray

from .perception_markers import (deleted_markers, goal_markers, range_marker,
                                 segment_marker, track_markers)


class LidarPerceptionVisualizer(Node):
    def __init__(self):
        super().__init__('lidar_perception_visualizer')
        defaults = {'fixed_frame': 'world', 'sensor_frame': 'VLP_16', 'goal_frame': 'world',
                    'goal_x': 0.0, 'goal_y': 4.0, 'dynamic_roi_radius': 6.0,
                    'cylinder_height': 1.0, 'prediction_steps': 20, 'ellipse_stride': 5,
                    'velocity_scale': 2.0, 'max_message_age': .3}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        p = lambda key: self.get_parameter(key).value
        self.frame, self.sensor_frame, self.goal_frame = (p(k) for k in ('fixed_frame', 'sensor_frame', 'goal_frame'))
        self.goal = (float(p('goal_x')), float(p('goal_y')))
        self.radius, self.max_age = float(p('dynamic_roi_radius')), float(p('max_message_age'))
        self.style = dict(height=float(p('cylinder_height')), steps=int(p('prediction_steps')),
                          ellipse_stride=int(p('ellipse_stride')), velocity_scale=float(p('velocity_scale')))
        if (not all((self.frame, self.sensor_frame, self.goal_frame)) or
                not all(math.isfinite(v) for v in self.goal) or
                not all(math.isfinite(v) and v > 0 for v in
                        (self.radius, self.max_age, self.style['height'], self.style['velocity_scale'])) or
                not 1 <= self.style['steps'] <= 100 or not 1 <= self.style['ellipse_stride'] <= 100):
            raise ValueError('invalid visualization parameters')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(MarkerArray, '/sa_srm_mpc/visualization/perception', 10)
        self.create_subscription(String, '/sa_srm_mpc/perception/scene', self.on_scene, 10)
        self.create_subscription(Obstacles, '/sa_srm_mpc/perception/world_raw_obstacles', self.on_raw, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.scene = self.raw = None
        self.scene_received = self.raw_received = 0.
        self.previous = set()
        self.last_ros = None
        # A steady timer also clears stale estimates when simulation time pauses.
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.1, self.publish, clock=self.steady_clock)

    def on_scene(self, message):
        self.scene_received = time.monotonic()
        try:
            scene = json.loads(message.data)
            if (not isinstance(scene, dict) or scene.get('valid') is not True or
                    scene.get('stamp_basis') != 'lidar_scan' or
                    not isinstance(scene.get('frame'), str) or not scene['frame'] or
                    not isinstance(scene.get('obstacles'), list) or
                    not isinstance(scene.get('static_track_estimates', []), list)):
                raise ValueError('invalid lidar scene')
            self.scene = scene
        except (ValueError, TypeError):
            self.scene = None

    def on_raw(self, message):
        self.raw, self.raw_received = message, time.monotonic()

    def on_goal(self, message):
        # Match the controller: goals in other frames are ignored, not silently
        # transformed into a target the controller never accepted.
        p = message.pose.position
        if message.header.frame_id == self.goal_frame and all(math.isfinite(v) for v in (p.x, p.y)):
            self.goal = (p.x, p.y)

    def publish(self):
        now = self.get_clock().now()
        sec, steady = now.nanoseconds * 1e-9, time.monotonic()
        stamp = now.to_msg()
        if self.last_ros is not None and sec < self.last_ros:
            self.scene = self.raw = None
        self.last_ros = sec
        markers = goal_markers(self.goal_frame, stamp, self.goal)
        try:
            tf = self.buffer.lookup_transform(self.frame, self.sensor_frame, Time())
            # Static-only transforms have a zero timestamp; dynamic chains must
            # remain fresh so a dead TF source cannot leave a moving range ring.
            tf_sec = Time.from_msg(tf.header.stamp).nanoseconds * 1e-9
            # Gazebo clock and TF arrive independently: the latest received TF
            # may be slightly ahead of our last /clock sample.
            if tf_sec == 0. or -.1 <= sec - tf_sec <= self.max_age:
                t = tf.transform.translation
                markers.append(range_marker(self.frame, stamp, (t.x, t.y), self.radius))
        except TransformException:
            pass
        scene = self.scene
        if scene is not None and steady - self.scene_received < self.max_age:
            try:
                start, end = float(scene['stamp']), float(scene['valid_until'])
                if (math.isfinite(start) and math.isfinite(end) and
                        0 <= sec - start < self.max_age and sec < end):
                    source_stamp = Time(seconds=start).to_msg()
                    for key, dynamic in (('obstacles', True), ('static_track_estimates', False)):
                        for track in scene.get(key, []):
                            try:
                                markers.extend(track_markers(track, scene['frame'], source_stamp, sec,
                                                             dynamic=dynamic, **self.style))
                            except (KeyError, TypeError, ValueError, OverflowError):
                                continue
            except (KeyError, TypeError, ValueError, OverflowError):
                pass
        if self.raw is not None and steady - self.raw_received < self.max_age:
            age = sec - Time.from_msg(self.raw.header.stamp).nanoseconds * 1e-9
            if self.raw.header.frame_id and 0 <= age < self.max_age:
                markers.append(segment_marker(self.raw, self.raw.header.stamp, self.max_age - age))
        current = {(m.ns, m.id) for m in markers}
        markers.extend(deleted_markers(self.previous, current, self.frame, stamp))
        self.previous = current
        self.publisher.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LidarPerceptionVisualizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
