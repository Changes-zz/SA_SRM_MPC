"""Experimental scan visibility and threat ranking helpers."""
import math
from collections import deque
import numpy as np


def scan_clears_point(scan, point, tf, margin=.25):
    """Require multiple valid beams to clear a lost target's projected disc."""
    q=tf.transform.rotation; tr=tf.transform.translation
    dx,dy=point[0]-tr.x,point[1]-tr.y
    yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    dist=math.hypot(dx,dy)
    if dist<=margin or not scan.ranges or scan.angle_increment<=0: return False
    angle=math.atan2(math.sin(math.atan2(dy,dx)-yaw),math.cos(math.atan2(dy,dx)-yaw))
    half=math.asin(min(1.,margin/dist)); indices=[]
    for theta in (angle-half,angle,angle+half):
        idx=round((theta-scan.angle_min)/scan.angle_increment)
        if idx<0 or idx>=len(scan.ranges): return False
        indices.append(idx)
    if len(set(indices)) < 2: return False
    values=[scan.ranges[i] for i in indices]
    return all(((math.isfinite(r) and scan.range_min<=r<=scan.range_max and r>dist+margin) or
                (r == float('inf') and scan.range_max>dist+margin)) for r in values)


def threat_score(obstacle, robot_xy, robot_velocity=(0.,0.), heading=(1.,0.)):
    mean=np.asarray(obstacle['mean']); delta=mean[:2]-np.asarray(robot_xy)
    distance=float(np.linalg.norm(delta)); relative=mean[2:]-np.asarray(robot_velocity)
    closing=-float(delta@relative)/max(distance,1e-9)
    ttc=distance/closing if closing>1e-3 else float('inf')
    ahead=float(delta@np.asarray(heading))>0
    # Rank short-time encounters first; distance resolves otherwise similar threats.
    return (min(ttc,30.) + (0. if ahead else 2.), distance)


def select_scene_obstacles(dynamic, static, robot_xy, robot_velocity, heading,
                           roi_radius, max_dynamic, max_static, *, static_roi_radius=None):
    """Bound dynamic and static inputs independently.

    The positional roi_radius remains the dynamic ROI for older callers.
    Ordinary exclusion outside the local static ROI is not an occlusion;
    dynamic omissions and either capacity overflow still restrict visibility.
    """
    static_roi_radius = roi_radius if static_roi_radius is None else static_roi_radius
    if not all(math.isfinite(v) and v > 0 for v in (roi_radius, static_roi_radius)):
        raise ValueError('invalid scene ROI')
    distance = lambda xy: math.hypot(xy[0]-robot_xy[0], xy[1]-robot_xy[1])
    nearby = [o for o in dynamic if distance(o['mean']) <= roi_radius]
    nearby.sort(key=lambda o: threat_score(o, robot_xy, robot_velocity, heading))
    static_near = sorted((x for x in static if distance(x) <= static_roi_radius), key=distance)
    truncated = (len(nearby) != len(dynamic) or len(nearby) > max_dynamic or
                 len(static_near) > max_static)
    return nearby[:max_dynamic], static_near[:max_static], truncated


def scene_visibility_complete(tracking_complete, dynamic, truncated, ignored_segments=False):
    """Known coasting/lost tracks and actual omissions restrict speed."""
    return (bool(tracking_complete) and not truncated and not ignored_segments and
            not any(o.get('status') == 'coasting' for o in dynamic))


def wall_supported_circle_indices(circles, segments, sensor_xy, tolerance=.03, min_length=.7):
    """Find circle fits overlapping the back of an observed long wall segment.

    A cylinder on the sensor side stays dynamic. Both the finite segment and
    the opaque-wall side test are required; an infinite line is insufficient.
    Returned discs must be retained as static geometry, never discarded.
    """
    sensor=np.asarray(sensor_xy,dtype=float);supported=[]
    for i,circle in enumerate(circles):
        center=np.asarray(circle[:2],dtype=float);radius=float(circle[2])
        for first,last in segments:
            a,b=np.asarray(first,dtype=float),np.asarray(last,dtype=float);v=b-a
            length=float(np.linalg.norm(v))
            if length < min_length:continue
            cross=lambda p:float(v[0]*(p[1]-a[1])-v[1]*(p[0]-a[0]))/length
            side=cross(sensor);candidate=cross(center)
            behind=(candidate*np.sign(side) <= tolerance)
            fraction=np.clip(float((center-a)@v)/(length*length),0.,1.)
            distance=float(np.linalg.norm(center-(a+fraction*v)))
            if abs(side)>tolerance and behind and distance<=radius+tolerance:
                supported.append(i);break
    return supported


def dynamic_supported_static_indices(circles, segments, dynamic, stamp, tolerance=.03):
    """Fresh active tracks support contained scan fragments; slow tracks never erase circles."""
    fast, slow = [], []
    for o in dynamic:
        try:
            mean, radius = np.asarray(o['mean'], dtype=float), float(o['radius'])
            observed = float(o['last_observation_stamp'])
            if (o.get('status') == 'active' and mean.shape == (4,) and np.isfinite(mean).all() and
                    math.isfinite(radius) and radius > 0 and abs(observed-stamp) < 1e-6):
                (fast if np.linalg.norm(mean[2:]) >= .12 else slow).append((mean[:2], radius))
        except (KeyError, TypeError, ValueError):
            continue
    long_walls = []
    for segment in segments:
        points = np.asarray(segment, dtype=float)
        if points.shape == (2, 2) and np.isfinite(points).all() and np.linalg.norm(points[1]-points[0]) >= .7:
            long_walls.append(points)
    def wall_contiguous(points):
        for a, b in long_walls:
            axis = b-a
            t = np.clip((points-a) @ axis / (axis @ axis), 0., 1.)
            if np.any(np.linalg.norm(points-(a+t[:, None]*axis), axis=1) <= .05):
                return True
            # A chord crossing a wall is wall-supported even if both ends are farther away.
            chord = points[1]-points[0]
            cross = lambda u, v: float(u[0]*v[1]-u[1]*v[0])
            denominator = cross(chord, axis)
            if abs(denominator) > 1e-12:
                along_chord = cross(a-points[0], axis) / denominator
                along_wall = cross(a-points[0], chord) / denominator
                if 0. <= along_chord <= 1. and 0. <= along_wall <= 1.:
                    return True
            # Protect short collinear continuations separated from an endpoint.
            unit = axis / np.linalg.norm(axis)
            chord = points[1]-points[0]
            length = np.linalg.norm(chord)
            perpendicular = np.abs((points-a)[:, 0]*unit[1]-(points-a)[:, 1]*unit[0])
            projection = (points-a) @ unit
            if (length > 0 and abs(chord @ unit) / length >= .98 and np.max(perpendicular) <= .05 and
                    np.max(projection) >= -.20 and np.min(projection) <= np.linalg.norm(axis)+.20):
                return True
        return False
    circle_indices, segment_indices = [], []
    for i, circle in enumerate(circles):
        c = np.asarray(circle, dtype=float)
        if c.shape == (3,) and np.isfinite(c).all() and c[2] > 0 and any(
                np.linalg.norm(c[:2]-center)+c[2] <= radius+tolerance for center, radius in fast):
            circle_indices.append(i)
    for i, segment in enumerate(segments):
        points = np.asarray(segment, dtype=float)
        if points.shape != (2, 2) or not np.isfinite(points).all():
            continue
        length = float(np.linalg.norm(points[1]-points[0]))
        if length < .7 and any(np.all(np.linalg.norm(points-center, axis=1) <= radius+tolerance)
                               for center, radius in fast):
            segment_indices.append(i)
        elif (not wall_contiguous(points) and any(length < min(.7, 2.*radius) and
                np.all(np.linalg.norm(points-center, axis=1) <= radius+tolerance) for center, radius in slow)):
            segment_indices.append(i)
    return circle_indices, segment_indices


def refine_fragmented_circles(circles, segments, enlargements, min_radius=.2, tolerance=.015):
    """Refit a circle supported by multiple nonparallel short scan fragments.

    The extractor can split one visible arc into a small circle and two lines.
    Refit only a well-conditioned, consistent ring of at least four endpoints;
    one line, parallel lines and long walls cannot establish a circle. Nothing
    is deleted here. The new disc encloses the old observed disc and all used
    endpoints, including the extractor's original radius enlargement.
    """
    refined = [tuple(c) for c in circles]
    for i, circle in enumerate(circles):
        center, old_radius = np.asarray(circle[:2], dtype=float), float(circle[2])
        search_radius = max(old_radius, min_radius)
        selected = []
        for segment in segments:
            points = np.asarray(segment, dtype=float)
            length = float(np.linalg.norm(points[1]-points[0]))
            distances = np.linalg.norm(points-center, axis=1)
            if (.04 <= length < min(.7, 2*search_radius) and
                    np.all(distances >= .5*search_radius) and
                    np.all(distances <= 1.6*search_radius+.03)):
                selected.append(points)
        if len(selected) < 2:
            continue
        directions = np.array([(p[1]-p[0])/np.linalg.norm(p[1]-p[0]) for p in selected])
        if np.min(np.abs(directions @ directions.T)) > math.cos(math.pi/9):
            continue
        points = np.unique(np.round(np.concatenate(selected), 10), axis=0)
        if len(points) < 4:
            continue
        origin = points.mean(axis=0)
        offset = points-origin
        matrix = 2*offset
        if np.linalg.cond(matrix) > 10:
            continue
        fitted = origin+np.linalg.lstsq(matrix, np.sum(offset*offset, axis=1), rcond=None)[0]
        distances = np.linalg.norm(points-fitted, axis=1)
        radius = float(np.mean(distances))
        shift = float(np.linalg.norm(fitted-center))
        if (not .5*search_radius <= radius <= 1.5*search_radius or
                shift > .6*search_radius or np.max(np.abs(distances-radius)) > tolerance):
            continue
        enlargement = max(0., float(enlargements[i]))
        radius = max(float(distances.max())+enlargement, old_radius+shift)
        refined[i] = (float(fitted[0]), float(fitted[1]), radius)
    return refined


class StaticClassifier:
    """Classify tracks with observation-time entry dwell and immediate exits.

    A zero-velocity consistency test is optional: passing it is not evidence
    that the covariance is calibrated or that an unseen object is stationary.
    """
    def __init__(self, window=12, speed=.07, displacement=.08,
                 exit_speed=.12, exit_displacement=.12, enter_duration=1.,
                 min_active_frames=10, max_gap=.25, radius_sigma=2.,
                 zero_speed_test=False):
        values = (speed, displacement, exit_speed, exit_displacement,
                  enter_duration, max_gap, radius_sigma)
        if (not isinstance(window, int) or not isinstance(min_active_frames, int) or
                window < 2 or not 2 <= min_active_frames <= window or
                not all(math.isfinite(v) for v in values) or
                min(speed, displacement, enter_duration, max_gap) <= 0 or
                exit_speed <= speed or exit_displacement <= displacement or radius_sigma < 0 or
                not isinstance(zero_speed_test, bool)):
            raise ValueError('invalid static classification parameters')
        self.window, self.speed, self.displacement = window, speed, displacement
        self.exit_speed, self.exit_displacement = exit_speed, exit_displacement
        self.enter_duration, self.min_active_frames, self.max_gap = enter_duration, min_active_frames, max_gap
        self.radius_sigma, self.zero_speed_test = radius_sigma, zero_speed_test
        self.history = {}

    def reset(self):
        self.history.clear()

    @staticmethod
    def _span(points):
        points = np.asarray(points, dtype=float)
        delta = points[:, None, :] - points[None, :, :]
        return float(np.max(np.linalg.norm(delta, axis=2)))

    def update(self, obstacles):
        alive = {o['id'] for o in obstacles}
        self.history = {k: v for k, v in self.history.items() if k in alive}
        dynamic, static = [], []
        for obstacle in obstacles:
            ident = obstacle['id']
            state = self.history.setdefault(ident, {'points': deque(maxlen=self.window), 'times': deque(maxlen=self.window),
                'entered': None, 'static': False, 'last_stamp': None})
            try:
                mean = np.asarray(obstacle['mean'], dtype=float)
                cov = np.asarray(obstacle['covariance'], dtype=float)
                stamp, radius = float(obstacle['stamp']), float(obstacle['radius'])
                if (mean.shape != (4,) or cov.shape != (4, 4) or not np.isfinite(mean).all() or
                        not np.isfinite(cov).all() or not math.isfinite(stamp) or stamp <= 0 or
                        not math.isfinite(radius) or radius <= 0 or
                        not np.allclose(cov, cov.T, rtol=1e-6, atol=1e-9) or
                        float(np.linalg.eigvalsh(cov)[0]) < -1e-9):
                    raise ValueError('invalid track distribution')
                gap = None if state['last_stamp'] is None else stamp-state['last_stamp']
                if gap is not None and (gap <= 0 or gap > self.max_gap):
                    state['points'].clear(); state['times'].clear(); state['entered'] = None; state['static'] = False
                    state.pop('static_circle', None)
                state['last_stamp'] = stamp
                if obstacle.get('status') != 'active':
                    state['points'].clear(); state['times'].clear(); state['entered'] = None; state['static'] = False
                    state.pop('static_circle', None)
                    dynamic.append(obstacle)
                    continue
                state['points'].append(mean[:2].copy())
                state['times'].append(stamp)
                spread = self._span(state['points'])
                velocity = float(np.linalg.norm(mean[2:]))
                if state['static'] and (velocity > self.exit_speed or spread > self.exit_displacement):
                    state['static'] = False; state['entered'] = None
                    state.pop('static_circle', None)
                zero_consistent = True
                if self.zero_speed_test:
                    velocity_cov = cov[2:4, 2:4]
                    if float(np.linalg.eigvalsh(velocity_cov)[0]) <= 1e-12:
                        zero_consistent = False
                    else:
                        zero_consistent = float(mean[2:] @ np.linalg.solve(velocity_cov, mean[2:])) < 5.991464547
                if not state['static']:
                    if velocity < self.speed and spread < self.displacement and zero_consistent:
                        if state['entered'] is None: state['entered'] = stamp
                        if (len(state['points']) >= self.min_active_frames and
                                stamp-state['entered'] >= self.enter_duration-1e-9 and
                                stamp-state['times'][0] >= self.enter_duration-1e-9):
                            state['static'] = True
                    else:
                        state['entered'] = None
                if state['static']:
                    sigma_position = math.sqrt(max(0., float(np.linalg.eigvalsh(cov[:2, :2])[-1])))
                    measured_radius = radius+self.radius_sigma*sigma_position
                    circle = state.get('static_circle')
                    if (circle is None or np.linalg.norm(mean[:2]-circle[:2]) >= .008 or
                            abs(measured_radius-circle[2]) >= .004):
                        circle = (float(mean[0]), float(mean[1]), measured_radius)
                        state['static_circle'] = circle
                    # Cover all centers and radii within the deadband, so holding
                    # the circle never shrinks the latest measured disc.
                    static.append([circle[0], circle[1], circle[2]+.008+.004])
                else:
                    dynamic.append(obstacle)
            except (KeyError, ValueError, TypeError, ArithmeticError, np.linalg.LinAlgError):
                state['points'].clear(); state['times'].clear(); state['entered'] = None; state['static'] = False
                state['last_stamp'] = None
                state.pop('static_circle', None)
                dynamic.append(obstacle)
        return dynamic, static
