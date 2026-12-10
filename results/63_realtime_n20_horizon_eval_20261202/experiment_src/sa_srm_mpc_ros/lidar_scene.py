"""Validated scan-stamped atomic scene contract and occlusion speed policy."""
import math
import numpy as np
from risk.monte_carlo import validate_prediction


def validate_scene(scene, expected_q, fixed_frame='world'):
    if not isinstance(scene, dict) or scene.get('valid') is not True or scene.get('frame') != fixed_frame or scene.get('stamp_basis') != 'lidar_scan' or type(scene.get('visibility_complete')) is not bool:
        raise ValueError('invalid scene health, frame or basis')
    stamp, until = float(scene['stamp']), float(scene['valid_until'])
    if not all(math.isfinite(x) for x in (stamp, until, expected_q)) or stamp <= 0 or until <= stamp or expected_q < 0:
        raise ValueError('invalid scene timestamps or acceleration')
    if not isinstance(scene.get('obstacles'), list) or not isinstance(scene.get('static_obstacles'), list):
        raise ValueError('missing scene obstacle arrays')
    statics = np.asarray(scene['static_obstacles'], dtype=float)
    if statics.size == 0: statics = np.empty((0,3))
    if statics.ndim != 2 or statics.shape[1] != 3 or not np.isfinite(statics).all() or np.any(statics[:,2] <= 0):
        raise ValueError('invalid static obstacles')
    obstacles=[]; ids=set()
    for o in scene['obstacles']:
        if not isinstance(o, dict) or not isinstance(o.get('id'), str) or not o['id'] or o['id'] in ids:
            raise ValueError('invalid or duplicate obstacle ID')
        ids.add(o['id'])
        t, end, q, dt, radius = (float(o[k]) for k in ('stamp','valid_until','acceleration_std','forecast_dt','radius'))
        if (o.get('valid') is not True or o.get('frame') != fixed_frame or o.get('stamp_basis') != 'lidar_scan' or
            not all(math.isfinite(x) for x in (t,end,q,dt,radius)) or t != stamp or end <= t or end > until + 1e-9 or
            abs(q-expected_q) > 1e-12 or dt <= 0 or radius <= 0):
            raise ValueError('invalid dynamic obstacle metadata')
        mean=np.asarray(o['mean'],dtype=float).reshape(1,4); cov=np.asarray(o['covariance'],dtype=float).reshape(1,4,4)
        validate_prediction({'mean_states':mean,'cov_states':cov})
        obstacles.append(o)
    return tuple(obstacles), tuple(tuple(float(x) for x in row) for row in statics), min([until]+[float(o['valid_until']) for o in obstacles]), scene['visibility_complete']


def scene_for_state(scene, received, state_stamp, ros, steady, expected_q, fixed_frame='world', *, steady_age=.3):
    obstacles, statics, deadline, visible=validate_scene(scene,expected_q,fixed_frame)
    stamp=float(scene['stamp'])
    if not all(math.isfinite(float(x)) for x in (received,state_stamp,ros,steady)) or not 0 <= steady-received < steady_age or not stamp <= state_stamp < deadline or ros+.1 > deadline:
        raise ValueError('scene missing, future or stale')
    return obstacles,statics,deadline,visible


class OcclusionSpeedPolicy:
    def __init__(self, base_limit, occluded_limit, hold_seconds):
        if not all(math.isfinite(x) and x>0 for x in (base_limit,occluded_limit,hold_seconds)):
            raise ValueError('invalid occlusion speed policy')
        self.base_limit,self.occluded_limit,self.hold_seconds=base_limit,occluded_limit,hold_seconds
        self.restricted_until=None

    def update(self, visible, steady):
        if type(visible) is not bool or not math.isfinite(steady): raise ValueError('invalid visibility')
        if not visible:self.restricted_until=steady+self.hold_seconds
        restricted=self.restricted_until is not None and steady < self.restricted_until
        if visible and not restricted:self.restricted_until=None
        return min(self.base_limit,self.occluded_limit) if restricted else self.base_limit


def reachable_speed_limit(target, base, speed, acceleration_min, dt):
    """Limit may temporarily exceed the target only by reachable braking distance."""
    values = (target, base, speed, acceleration_min, dt)
    if not all(math.isfinite(v) for v in values) or not 0 < target <= base or acceleration_min >= 0 or dt <= 0:
        raise ValueError('invalid speed ramp inputs')
    return max(target, min(base, speed + acceleration_min*dt + .005))
