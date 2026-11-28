"""RViz geometry from lidar estimates only; no simulator or map inputs."""
import math

import numpy as np
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from visualization_msgs.msg import Marker

# Same visual material as scene1_obstacles.py's Gazebo cylinder models.
DYNAMIC_BLUE = (0.12, 0.42, 0.95, 1.0)
RED = (1.0, 0.06, 0.04, 0.95)
STATIC = (0.9, 0.45, 0.05, 1.0)
ORANGE = (1.0, 0.48, 0.06, 1.0)
YELLOW = (1.0, 0.88, 0.05, 1.0)
GREEN = (0.12, 1.0, 0.12, 1.0)


def marker(frame, stamp, namespace, ident, kind, color, lifetime=.35):
    m = Marker()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.ns, m.id, m.type, m.action = namespace, ident, kind, Marker.ADD
    m.pose.orientation.w = 1.0
    m.color.r, m.color.g, m.color.b, m.color.a = color
    m.lifetime = Duration(seconds=float(lifetime)).to_msg()
    return m


def point(x, y, z):
    return Point(x=float(x), y=float(y), z=float(z))


def ellipse_points(mean, covariance, z=.14, samples=64):
    """Joint 2-D 95% Gaussian contour: chi-square(2) = 5.991464547."""
    values, axes = np.linalg.eigh(covariance[:2, :2])
    radii = np.sqrt(5.991464547107979 * np.maximum(values, 0.0))
    return [point(*(mean[:2] + axes @ (radii * [math.cos(t), math.sin(t)])), z)
            for t in np.linspace(0., 2. * math.pi, samples + 1)]


def forecast(track, steps):
    """Use the estimator's CV model, dt and per-step acceleration covariance."""
    mean = np.asarray(track['mean'], dtype=float)
    cov = np.asarray(track['covariance'], dtype=float)
    dt, sigma = float(track['forecast_dt']), float(track['acceleration_std'])
    if (mean.shape != (4,) or cov.shape != (4, 4) or
            not np.isfinite(mean).all() or not np.isfinite(cov).all() or
            not math.isfinite(dt) or not 0 < dt <= 10. or
            not math.isfinite(sigma) or sigma < 0):
        raise ValueError('invalid track distribution')
    if not np.allclose(cov, cov.T, atol=1e-10, rtol=0) or np.linalg.eigvalsh(cov)[0] < -1e-10:
        raise ValueError('invalid track covariance')
    a = np.eye(4)
    a[0, 2] = a[1, 3] = dt
    g = np.vstack((.5 * dt ** 2 * np.eye(2), dt * np.eye(2)))
    q = sigma ** 2 * g @ g.T
    states = [(mean.copy(), cov.copy())]
    for _ in range(steps):
        mean, cov = a @ mean, a @ cov @ a.T + q
        states.append((mean.copy(), cov.copy()))
    return states


def track_markers(track, frame, stamp, now, *, dynamic, height=1.0,
                  steps=20, ellipse_stride=5, velocity_scale=2.0):
    if (track.get('valid') is not True or track.get('stamp_basis') != 'lidar_scan' or
            track.get('frame') != frame):
        raise ValueError('track must be a lidar estimate in the scene frame')
    start, end, radius = (float(track[k]) for k in ('stamp', 'valid_until', 'radius'))
    if not all(math.isfinite(v) for v in (start, end, radius)) or radius <= 0:
        raise ValueError('invalid track metadata')
    if not start <= now < end:
        return []
    states = forecast(track, steps if dynamic else 0)
    mean = states[0][0]
    namespace = ('dynamic/' if dynamic else 'static/') + str(track['id'])
    life = min(.35, end - now)
    m = marker(frame, stamp, namespace, 0, Marker.CYLINDER, DYNAMIC_BLUE if dynamic else STATIC, life)
    m.pose.position = point(*mean[:2], height * .5)
    m.scale.x = m.scale.y = 2. * radius
    m.scale.z = height
    result = [m]
    label = marker(frame, stamp, namespace, 1, Marker.TEXT_VIEW_FACING,
                   RED if dynamic else ORANGE, life)
    label.pose.position = point(*mean[:2], height + .25)
    label.scale.z = .23
    speed = float(np.linalg.norm(mean[2:]))
    label.text = f'DYN {track["id"]} {speed:.2f} m/s' if dynamic else f'STATIC {track["id"]}'
    result.append(label)
    if not dynamic:
        return result
    # The cylinder material matches Gazebo. The reference video's red center
    # point and speed arrow are diagnostic overlays on the lidar estimate.
    center = marker(frame, stamp, namespace, 5, Marker.SPHERE, RED, life)
    center.pose.position = point(*mean[:2], height + .025)
    center.scale.x = center.scale.y = center.scale.z = min(.09, radius * .4)
    result.append(center)
    # An almost stationary dynamic estimate keeps its DYN label, without a
    # degenerate arrow. Classification remains entirely upstream's decision.
    if speed > 1e-3:
        arrow = marker(frame, stamp, namespace, 2, Marker.ARROW, RED, life)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .10, .22, .24
        arrow.points = [point(*mean[:2], height + .025),
                        point(*(mean[:2] + velocity_scale * mean[2:]), height + .025)]
        result.append(arrow)
    path = marker(frame, stamp, namespace, 3, Marker.LINE_STRIP, RED, life)
    path.scale.x = .055
    path.points = [point(*state[:2], .16) for state, _ in states]
    result.append(path)
    for k in range(0, steps + 1, ellipse_stride):
        ellipse = marker(frame, stamp, namespace, 10 + k, Marker.LINE_STRIP,
                         (1.0, .06, .04, .55), life)
        ellipse.scale.x = .025
        ellipse.points = ellipse_points(*states[k])
        result.append(ellipse)
    return result


def segment_marker(raw, stamp, lifetime=.3):
    m = marker(raw.header.frame_id, stamp, 'lidar_segments', 0, Marker.LINE_LIST,
               (1.0, .75, .08, 1.0), lifetime)
    m.scale.x = .10
    for segment in raw.segments:
        a, b = segment.first_point, segment.last_point
        if all(math.isfinite(v) for v in (a.x, a.y, b.x, b.y)):
            m.points.extend((point(a.x, a.y, .20), point(b.x, b.y, .20)))
    return m


def range_marker(frame, stamp, center, radius):
    m = marker(frame, stamp, 'dynamic_sensing_range', 0, Marker.LINE_STRIP, YELLOW)
    m.scale.x = .025
    m.points = [point(center[0] + radius * math.cos(t), center[1] + radius * math.sin(t), .08)
                for t in np.linspace(0., 2. * math.pi, 129)]
    return m


def goal_markers(frame, stamp, goal):
    result = []
    for i, radius in enumerate((.16, .32)):
        m = marker(frame, stamp, 'goal', i, Marker.LINE_STRIP, GREEN)
        m.scale.x = .045
        m.points = [point(goal[0] + radius * math.cos(t), goal[1] + radius * math.sin(t), .10)
                    for t in np.linspace(0., 2. * math.pi, 65)]
        result.append(m)
    cross = marker(frame, stamp, 'goal', 2, Marker.LINE_LIST, GREEN)
    cross.scale.x = .045
    cross.points = [point(goal[0] + dx, goal[1] + dy, .10)
                    for dx, dy in ((-.43, 0), (.43, 0), (0, -.43), (0, .43))]
    result.append(cross)
    label = marker(frame, stamp, 'goal', 3, Marker.TEXT_VIEW_FACING, GREEN)
    label.pose.position = point(*goal, .6)
    label.scale.z, label.text = .3, 'GOAL'
    result.append(label)
    return result


def deleted_markers(previous, current, frame, stamp):
    """Delete disappeared IDs and obsolete dynamic/static classification glyphs."""
    result = []
    for ns, ident in sorted(previous - current):
        m = marker(frame, stamp, ns, ident, Marker.SPHERE, RED)
        m.action = Marker.DELETE
        result.append(m)
    return result
