"""Scan-time multi-object Stage 2 tracking, independent of ROS transport."""
from collections import deque
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from .obstacle_tracking import ObstacleTracking


class LidarTracks:
    """Track scan-stamped circles and coast briefly after missed observations.

    Expiry means the track is no longer reported, not that its former location
    is known to be free. Consumers must use the visibility/health diagnostics.
    """
    def __init__(self, dt=.1, horizon=20, measurement_std=.15,
                 acceleration_std=.05, max_age=.3, gate=.35, min_radius=.2,
                 max_coast_age=.7, radius_window=5, max_lost_age=2.5, v_turn_allowance=.5, fixed_frame='world'):
        if not all(math.isfinite(v) and v > 0 for v in
                   (dt, measurement_std, max_age, max_coast_age, gate, min_radius, max_lost_age, v_turn_allowance)):
            raise ValueError('invalid tracking parameters')
        if not isinstance(radius_window, int) or radius_window < 1:
            raise ValueError('invalid radius window')
        if not isinstance(fixed_frame, str) or not fixed_frame or fixed_frame.startswith('/'):
            raise ValueError('invalid fixed frame')
        self.fixed_frame = fixed_frame
        self.dt, self.horizon = dt, horizon
        self.measurement_std, self.acceleration_std = measurement_std, acceleration_std
        self.max_age, self.max_coast_age, self.gate, self.min_radius = max_age, max_coast_age, gate, min_radius
        self.max_lost_age, self.v_turn_allowance = max_lost_age, v_turn_allowance
        self.radius_window = radius_window
        self.tracks, self.next_id, self.stamp = {}, 1, None
        self.lost_tracks = []

    def reset(self):
        self.tracks, self.stamp = {}, None
        self.lost_tracks = []

    def update(self, stamp, circles, upstream_ids=None, sensor_xy=None, roi_radius=None, clear_region=None):
        if not math.isfinite(stamp) or stamp <= 0 or (self.stamp is not None and stamp <= self.stamp):
            raise ValueError('scan stamp must be positive and strictly increasing')
        obs = []
        for circle in circles:
            x, y, radius = map(float, circle)
            if not all(math.isfinite(v) for v in (x, y, radius)) or radius <= 0:
                raise ValueError('invalid circle')
            obs.append((x, y, max(radius, self.min_radius)))
        if sensor_xy is not None:
            sensor_xy = np.asarray(sensor_xy, dtype=float)
            if sensor_xy.shape != (2,) or not np.isfinite(sensor_xy).all() or roi_radius is None or not math.isfinite(roi_radius) or roi_radius <= 0:
                raise ValueError('invalid sensor position or ROI')
        expired, tentative_discarded = [], []
        for ident, track in list(self.tracks.items()):
            tracker = track['tracker']
            mean = tracker.predictor.filter.mean
            tentative = track.get('hits', 2) < 2
            if tracker.stamp is None or tracker.last_observation is None:
                expired.append(ident)
                if not tentative and np.isfinite(mean).all():
                    self.lost_tracks.append({'position': mean[:2].copy(), 'velocity': mean[2:].copy(),
                                             'stamp': stamp, 'uid': track.get('upstream_uid'), 'id': ident, 'track': None})
                del self.tracks[ident]
                continue
            projected = mean[:2] + mean[2:] * (stamp-tracker.stamp)
            outside = sensor_xy is not None and np.linalg.norm(projected-sensor_xy) > roi_radius
            if outside or stamp-tracker.last_observation > (self.max_age if tentative else self.max_coast_age):
                expired.append(ident)
                if tentative: tentative_discarded.append(ident)
                if not outside and not tentative:
                    self.lost_tracks.append({'position': projected.copy(), 'velocity': mean[2:].copy(),
                                             'stamp': stamp, 'uid': track.get('upstream_uid'), 'id': ident, 'track': track})
                del self.tracks[ident]
        pending, aged_out = [], []
        for lost in self.lost_tracks:
            projected = lost['position'] + lost['velocity'] * (stamp-lost['stamp'])
            outside = sensor_xy is not None and np.linalg.norm(projected-sensor_xy) > roi_radius
            visible = clear_region is not None and clear_region(projected)
            # A finite hypothesis lifetime is not a scan proving free space.
            # Report retirement separately; coasting and live omissions remain.
            previous = lost.get('track')
            last_seen = previous['tracker'].last_observation if previous is not None else lost['stamp']
            if stamp-last_seen > self.max_lost_age:
                aged_out.append(lost['id'])
            elif not outside and not visible:
                pending.append(lost)
        self.lost_tracks = pending
        if upstream_ids is None:
            upstream_ids = [None] * len(obs)
        if len(upstream_ids) != len(obs):
            raise ValueError('upstream IDs must match observation count')
        if sensor_xy is not None:
            # Apply the configured tracking domain before births as well as
            # expiry. Otherwise a distant return is deleted and re-created
            # every scan and can falsely look like a truncated nearby track.
            inside=[i for i,circle in enumerate(obs) if np.linalg.norm(np.asarray(circle[:2])-sensor_xy)<=roi_radius]
            obs=[obs[i] for i in inside]
            upstream_ids=[upstream_ids[i] for i in inside]
        # Restore a recently lost posterior only when a unique, consistent
        # upstream UID and predicted position both support the match.
        restored = {}
        for i, circle in enumerate(obs):
            candidates = [lost for lost in self.lost_tracks
                          if lost.get('track') is not None and upstream_ids[i] is not None and lost['uid'] == upstream_ids[i]
                          and lost['track']['tracker'].last_observation is not None
                          and stamp-lost['track']['tracker'].last_observation <= lost['track']['tracker'].max_gap
                          and stamp-lost['stamp'] <= 4.
                          and np.linalg.norm(lost['position'] + lost['velocity']*(stamp-lost['stamp']) - np.asarray(circle[:2])) <= self.gate]
            active_uid = any(t.get('upstream_uid') == upstream_ids[i] for t in self.tracks.values())
            if len(candidates) == 1 and not active_uid:
                lost = candidates[0]
                self.tracks[lost['id']] = lost['track']
                restored[lost['id']] = i
                self.lost_tracks = [item for item in self.lost_tracks if item is not lost]
        ids = list(self.tracks)
        cost = np.full((len(ids), len(obs)), 1e6)
        for i, ident in enumerate(ids):
            tracker = self.tracks[ident]['tracker']
            mean = tracker.predictor.filter.mean
            predicted = mean[:2] + mean[2:] * (stamp-tracker.stamp)
            for j, circle in enumerate(obs):
                track_uid = self.tracks[ident].get('upstream_uid')
                distance = float(np.linalg.norm(predicted-circle[:2]))
                if track_uid is not None and upstream_ids[j] is not None and track_uid != upstream_ids[j]:
                    # Timer-based upstream IDs are hints. A replacement UID
                    # must not create a duplicate when the old UID vanished
                    # and the geometry has one mutually unique close match.
                    tight_gate = min(self.gate, .2)
                    nearby_observations = sum(np.linalg.norm(predicted-np.asarray(o[:2])) <= tight_gate for o in obs)
                    nearby_tracks = sum(np.linalg.norm(
                        t['tracker'].predictor.filter.mean[:2] +
                        t['tracker'].predictor.filter.mean[2:]*(stamp-t['tracker'].stamp)-np.asarray(circle[:2])) <= tight_gate
                        for t in self.tracks.values())
                    if (track_uid in upstream_ids or any(t.get('upstream_uid') == upstream_ids[j] for t in self.tracks.values()) or
                            distance > tight_gate or nearby_observations != 1 or nearby_tracks != 1):
                        continue
                if distance <= self.gate:
                    cost[i, j] = distance
        matched, used = {}, set()
        for ident, index in restored.items():
            matched[ident] = index
            used.add(index)
            cost[ids.index(ident), :] = 1e6
            cost[:, index] = 1e6
        if cost.size:
            for i, j in zip(*linear_sum_assignment(cost)):
                if cost[i, j] < 1e6:
                    matched[ids[i]] = j
                    used.add(j)
        for ident in ids:
            track = self.tracks[ident]
            index = matched.get(ident)
            if index is None and track.get('hits', 2) < 2:
                expired.append(ident)
                tentative_discarded.append(ident)
                del self.tracks[ident]
                continue
            if index is not None:
                track['hits'] = track.get('hits', 2) + 1
                track['radii'].append(obs[index][2])
                if upstream_ids[index] is not None:
                    track['upstream_uid'] = upstream_ids[index]
            previous_mean = track['tracker'].predictor.filter.mean.copy()
            result = track['tracker'].step(stamp, obs[index][:2] if index is not None else None)
            if result is None or track['tracker'].stamp is None or track['tracker'].last_observation is None:
                expired.append(ident)
                if track.get('hits', 2) >= 2 and np.isfinite(previous_mean).all():
                    self.lost_tracks.append({'position': previous_mean[:2].copy(), 'velocity': previous_mean[2:].copy(),
                                             'stamp': stamp, 'uid': track.get('upstream_uid'), 'id': ident, 'track': None})
                del self.tracks[ident]
                continue
            track['result'] = result
            track['status'] = 'active' if index is not None else 'coasting'
        births = {}
        for index, circle in enumerate(obs):
            if index in used:
                continue
            ident = f'lidar_{self.next_id}'
            self.next_id += 1
            births[index] = ident
            tracker = ObstacleTracking(self.dt, self.horizon, self.measurement_std,
                                       self.acceleration_std, max_gap=max(5., self.max_coast_age*2))
            self.tracks[ident] = {'tracker': tracker, 'radii': deque([circle[2]], maxlen=self.radius_window),
                                  'result': tracker.step(stamp, circle[:2]), 'status': 'tentative', 'hits': 1, 'upstream_uid': upstream_ids[index]}
        # Reconcile only bookkeeping, never transplant a turning target's old
        # velocity into a new posterior. Unknown replacement UIDs must be new
        # births, and both sides of the spatial match must be unique.
        candidates = {}
        for i, circle in enumerate(obs):
            for k, lost in enumerate(self.lost_tracks):
                same_uid = upstream_ids[i] is not None and upstream_ids[i] == lost['uid']
                if not same_uid and (i in used or lost['uid'] is not None and lost['uid'] in upstream_ids):
                    continue
                age = max(0., stamp-lost['stamp'])
                projected = lost['position'] + lost['velocity']*age
                gate = self.gate + self.v_turn_allowance*age
                if np.linalg.norm(projected-np.asarray(circle[:2])) <= gate:
                    candidates.setdefault(i, []).append(k)
        resolved = {ks[0] for i, ks in candidates.items() if len(ks) == 1 and
                    sum(ks[0] in other for other in candidates.values()) == 1}
        # A uniquely reconciled return belongs to an already confirmed lost
        # object. Exempt it from birth confirmation without copying old velocity.
        for i, ks in candidates.items():
            if len(ks) == 1 and ks[0] in resolved and i in births:
                track = self.tracks[births[i]]
                track['hits'], track['status'] = 2, 'active'
        reconciled = [lost['id'] for k, lost in enumerate(self.lost_tracks) if k in resolved]
        self.lost_tracks = [lost for k, lost in enumerate(self.lost_tracks) if k not in resolved]
        self.stamp = stamp
        obstacles = []
        for ident, track in self.tracks.items():
            if track.get('hits', 2) < 2:
                continue
            mean, cov, _ = track['result']
            radius = max(self.min_radius, float(np.percentile(track['radii'], 75)))
            obstacles.append({'id': ident, 'frame': self.fixed_frame, 'stamp': stamp,
                              'valid_until': stamp+self.max_age, 'stamp_basis': 'lidar_scan',
                              'valid': True, 'status': track['status'], 'radius': radius,
                              'upstream_uid': track.get('upstream_uid'),
                              'last_observation_stamp': track['tracker'].last_observation,
                              'forecast_dt': self.dt, 'acceleration_std': self.acceleration_std,
                              'mean': mean.tolist(), 'covariance': cov.tolist()})
        return {'frame': self.fixed_frame, 'stamp': stamp, 'valid_until': stamp+self.max_age,
                'stamp_basis': 'lidar_scan', 'valid': True, 'obstacles': obstacles,
                'static_obstacles': [], 'expired_ids': expired,
                'lost_aged_out_ids': aged_out, 'lost_reconciled_ids': reconciled,
                'tentative_count': sum(t.get('hits', 2) < 2 for t in self.tracks.values()),
                'tentative_discarded_ids': tentative_discarded,
                'visibility_complete': not self.lost_tracks and not any(t.get('hits', 2) < 2 for t in self.tracks.values()),
                'occlusion_count': len(self.lost_tracks)}
