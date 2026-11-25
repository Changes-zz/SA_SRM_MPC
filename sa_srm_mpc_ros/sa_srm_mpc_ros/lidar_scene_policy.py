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
                           roi_radius, max_dynamic, max_static):
    """Select bounded inputs and report any omitted scene geometry."""
    distance = lambda xy: math.hypot(xy[0]-robot_xy[0], xy[1]-robot_xy[1])
    nearby = [o for o in dynamic if distance(o['mean']) <= roi_radius]
    nearby.sort(key=lambda o: threat_score(o, robot_xy, robot_velocity, heading))
    static_near = sorted((x for x in static if distance(x) <= roi_radius), key=distance)
    truncated = (len(nearby) != len(dynamic) or len(static_near) != len(static) or
                 len(nearby) > max_dynamic or len(static_near) > max_static)
    return nearby[:max_dynamic], static_near[:max_static], truncated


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
