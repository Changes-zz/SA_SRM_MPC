"""Check geometric meaning, lidar provenance, stale cleanup and ego-frame alignment."""
import json
import math
import time

import numpy as np
import pytest
import rclpy
from builtin_interfaces.msg import Time as Stamp
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from obstacle_detector.msg import Obstacles, SegmentObstacle
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from sa_srm_mpc_ros.exploration_visualizer import FLOOR_COLOR, WALL_COLORS, StyledExplorationVisualizer
from sa_srm_mpc_ros.lidar_perception_visualizer import LidarPerceptionVisualizer
from sa_srm_mpc_ros.perception_markers import ellipse_points, forecast, track_markers


def track(stamp=10., **updates):
    return {'id': 'lidar_1', 'frame': 'world', 'stamp': stamp, 'valid_until': stamp + .3,
            'stamp_basis': 'lidar_scan', 'valid': True, 'radius': .2,
            'forecast_dt': .1, 'acceleration_std': .4,
            'mean': [1., 2., .3, -.4], 'covariance': np.diag([.04, .01, .09, .16]).tolist(),
            **updates}


def test_ellipse_is_joint_95_percent_contour_with_rotated_axes():
    theta = .7
    rotation = np.array([[math.cos(theta), -math.sin(theta)], [math.sin(theta), math.cos(theta)]])
    cov = np.eye(4)
    cov[:2, :2] = rotation @ np.diag([.04, .25]) @ rotation.T
    mean = np.array([3., -2., 0., 0.])
    for p in ellipse_points(mean, cov):
        delta = np.array([p.x, p.y]) - mean[:2]
        assert delta @ np.linalg.solve(cov[:2, :2], delta) == pytest.approx(5.991464547107979)


def test_prediction_matches_estimator_and_static_has_no_motion_glyphs():
    from prediction.kalman_filter import transition_matrix, acceleration_process_covariance
    t = track()
    states = forecast(t, 20)
    a = transition_matrix(.1)
    cov = np.asarray(t['covariance'])
    for i, (mean, actual_cov) in enumerate(states):
        np.testing.assert_allclose(mean[:2], np.array([1., 2.]) + i * .1 * np.array([.3, -.4]))
        np.testing.assert_allclose(actual_cov, cov)
        cov = a @ cov @ a.T + acceleration_process_covariance(.1, .4)
    dyn = track_markers(t, 'world', Stamp(sec=10), 10.1, dynamic=True)
    arrow = next(m for m in dyn if m.type == Marker.ARROW)
    assert arrow.points[1].x - arrow.points[0].x == pytest.approx(.6)
    assert arrow.points[1].y - arrow.points[0].y == pytest.approx(-.8)
    assert any('0.50 m/s' in m.text for m in dyn)
    body = next(m for m in dyn if m.id == 0)
    center = next(m for m in dyn if m.id == 5)
    assert body.scale.x == 2 * t['radius'] and body.scale.z == 1.
    assert (body.color.r, body.color.g, body.color.b) == pytest.approx((.12, .42, .95))
    assert center.color.r == 1.
    assert arrow.points[0].z > 1.
    static = track_markers(t, 'world', Stamp(sec=10), 10.1, dynamic=False)
    assert {m.type for m in static} == {Marker.CYLINDER, Marker.TEXT_VIEW_FACING}
    assert static[1].text == 'STATIC lidar_1'
    assert (static[0].color.r, static[0].color.g, static[0].color.b) == pytest.approx((.9, .45, .05))


@pytest.mark.parametrize('update', [dict(stamp_basis='gazebo_world_update'), dict(frame='odom'),
                                  dict(covariance=(-np.eye(4)).tolist()), dict(mean=[float('nan')]*4)])
def test_invalid_or_non_lidar_tracks_never_render(update):
    with pytest.raises(ValueError):
        track_markers(track(**update), 'world', Stamp(sec=10), 10.1, dynamic=True)


@pytest.fixture
def ros():
    rclpy.init()
    nodes = []
    yield nodes
    for node in reversed(nodes):
        node.destroy_node()
    rclpy.shutdown()


def test_live_topics_classification_timeout_and_read_only_graph(ros):
    node = LidarPerceptionVisualizer()
    probe = Node('visualization_test_probe')
    ros.extend([node, probe])
    sensor_tf = TransformStamped()
    sensor_tf.header.frame_id, sensor_tf.child_frame_id = 'world', 'VLP_16'
    sensor_tf.transform.rotation.w = 1.
    sensor_tf.transform.translation.x, sensor_tf.transform.translation.y = 2., 3.
    node.buffer.set_transform_static(sensor_tf, 'test')
    received = []
    probe.create_subscription(MarkerArray, '/sa_srm_mpc/visualization/perception', received.append, 10)
    from std_msgs.msg import String
    scene_pub = probe.create_publisher(String, '/sa_srm_mpc/perception/scene', 10)
    raw_pub = probe.create_publisher(Obstacles, '/sa_srm_mpc/perception/world_raw_obstacles', 10)
    end = time.monotonic() + 3.
    while time.monotonic() < end and (scene_pub.get_subscription_count() < 1 or raw_pub.get_subscription_count() < 1):
        rclpy.spin_once(node, timeout_sec=.01)
        rclpy.spin_once(probe, timeout_sec=.01)
    assert scene_pub.get_subscription_count() == 1
    now = node.get_clock().now()
    sec = now.nanoseconds * 1e-9
    t = track(stamp=sec)
    scene = {'frame': 'world', 'stamp': sec, 'valid_until': sec+.3, 'valid': True,
             'stamp_basis': 'lidar_scan', 'obstacles': [t], 'static_track_estimates': []}
    raw = Obstacles()
    raw.header.frame_id, raw.header.stamp = 'world', now.to_msg()
    segment = SegmentObstacle()
    segment.first_point, segment.last_point = Point(x=1., y=1.), Point(x=2., y=1.)
    raw.segments = [segment]

    def pump_until(predicate, timeout=1.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.005)
            rclpy.spin_once(probe, timeout_sec=.005)
            if received and predicate(received[-1].markers):
                return received[-1].markers
        pytest.fail('expected marker state was not published')

    scene_pub.publish(String(data=json.dumps(scene)))
    raw_pub.publish(raw)
    ms = pump_until(lambda ms: any(m.type == Marker.ARROW and m.action == Marker.ADD for m in ms)
                    and any(m.ns == 'lidar_segments' for m in ms))
    ring = next(m for m in ms if m.ns == 'dynamic_sensing_range')
    assert (ring.points[0].x, ring.points[0].y) == pytest.approx((8., 3.))
    goal = PoseStamped()
    goal.header.frame_id = 'unaccepted_frame'
    goal.pose.position.x = 100.
    node.on_goal(goal)
    assert node.goal == (0., 4.)
    goal.header.frame_id = 'world'
    node.on_goal(goal)
    assert node.goal == (100., 0.)
    # Dynamic -> static must remove the old arrow, forecasts and ellipses.
    scene['obstacles'], scene['static_track_estimates'] = [], [t]
    scene_pub.publish(String(data=json.dumps(scene)))
    ms = pump_until(lambda ms: any(m.ns == 'dynamic/lidar_1' and m.id == 2 and m.action == Marker.DELETE for m in ms))
    assert any(m.text == 'STATIC lidar_1' for m in ms)
    assert not any(m.action == Marker.ADD and m.type == Marker.ARROW for m in ms)
    # No messages: expired tracks and wall segments must be explicitly deleted.
    ms = pump_until(lambda ms: any(m.ns == 'static/lidar_1' and m.action == Marker.DELETE for m in ms))
    pump_until(lambda ms: all(m.action != Marker.ADD or m.ns in ('goal', 'dynamic_sensing_range') for m in ms))
    # A malformed/invalid message also replaces the old scene instead of coasting it.
    node.on_scene(String(data='null'))
    assert node.scene is None
    node.on_scene(String(data=json.dumps({**scene, 'stamp_basis': 'gazebo_world_update'})))
    assert node.scene is None
    pubs = probe.get_publisher_names_and_types_by_node(node.get_name(), node.get_namespace())
    assert {name for name, _ in pubs} <= {'/rosout', '/parameter_events', '/sa_srm_mpc/visualization/perception'}
    subs = probe.get_subscriber_names_and_types_by_node(node.get_name(), node.get_namespace())
    assert not any('gazebo' in name or 'ground_truth' in name for name, _ in subs)


def test_reused_map_palette_wall_height_and_transformed_driven_trail(ros):
    node = StyledExplorationVisualizer()
    ros.append(node)
    published_map, published_trail = [], []

    class Capture:
        def __init__(self, result): self.result = result
        def publish(self, message): self.result.append(message)

    node.map_3d_publisher.publisher = Capture(published_map)
    node.trail_publisher = Capture(published_trail)
    grid = OccupancyGrid()
    grid.header.frame_id = 'world'
    grid.info.width, grid.info.height, grid.info.resolution = 2, 1, 1.
    grid.data = [0, 100]
    node._map_callback(grid)
    free, *bands = published_map[-1].markers
    assert (free.color.r, free.color.g, free.color.b, free.color.a) == pytest.approx(FLOOR_COLOR)
    assert free.scale.x == free.scale.y == 1.
    assert len(bands) == 5
    assert sum(b.scale.z for b in bands) == pytest.approx(1.5)
    for index, band in enumerate(bands):
        assert (band.color.r, band.color.g, band.color.b) == pytest.approx(WALL_COLORS[index])
        assert (band.points[0].x, band.points[0].y) == (1.5, .5)
        assert band.points[0].z == pytest.approx((index+.5)*.3)
    assert node.get_parameter('show_navigation_graph').value is False
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'world', 'odom'
    tf.transform.translation.x = 10.
    tf.transform.rotation.z = math.sin(math.pi/4)
    tf.transform.rotation.w = math.cos(math.pi/4)
    node.buffer.set_transform_static(tf, 'test')
    odom = Odometry()
    odom.header.frame_id, odom.header.stamp = 'odom', Stamp(sec=10)
    odom.pose.pose.position.x = 1.
    node._odom_callback(odom)
    pose = published_trail[-1].poses[0]
    assert published_trail[-1].header.frame_id == 'world'
    assert (pose.pose.position.x, pose.pose.position.y) == pytest.approx((10., 1.))
    odom.header.stamp = Stamp(sec=1)
    odom.pose.pose.position.x = 2.
    node._odom_callback(odom)
    assert len(published_trail[-1].poses) == 1


def test_range_ring_tolerates_clock_tf_delivery_skew_but_not_stale_tf(ros):
    node = LidarPerceptionVisualizer()
    ros.append(node)
    captured = []

    class Capture:
        def publish(self, message): captured.append(message)

    node.publisher = Capture()
    now = node.get_clock().now().nanoseconds * 1e-9
    from rclpy.time import Time
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'world', 'VLP_16'
    tf.transform.rotation.w = 1.
    tf.transform.translation.x = 2.
    tf.header.stamp = Time(seconds=now+.05).to_msg()
    node.buffer.set_transform(tf, 'test')
    node.publish()
    assert any(m.ns == 'dynamic_sensing_range' and m.action == Marker.ADD for m in captured[-1].markers)
    node.buffer.clear()
    tf.header.stamp = Time(seconds=now-1.).to_msg()
    node.buffer.set_transform(tf, 'test')
    node.publish()
    assert any(m.ns == 'dynamic_sensing_range' and m.action == Marker.DELETE for m in captured[-1].markers)
