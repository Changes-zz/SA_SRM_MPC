#!/usr/bin/env python3
"""Evaluate recorded scan-time circles against source-stamped Gazebo truth."""
import argparse
import json
import math
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.stats import chi2


def truth_at(samples, stamp, velocity_window=.15, max_gap=.12):
    times, xy = samples
    if len(times) < 2 or stamp-velocity_window < times[0] or stamp+velocity_window > times[-1]:
        return None
    def position(t):
        i = int(np.searchsorted(times, t))
        if i == 0 or i == len(times) or times[i]-times[i-1] > max_gap:
            return None
        return np.array([np.interp(t, times[i-1:i+1], xy[i-1:i+1, j]) for j in range(2)])
    center, before, after = position(stamp), position(stamp-velocity_window), position(stamp+velocity_window)
    if center is None or before is None or after is None:
        return None
    return np.r_[center, (after-before)/(2*velocity_window)]


def matches(truth, observed, gate):
    if not truth or not observed:
        return []
    a, b = np.asarray(truth), np.asarray(observed)
    cost = np.linalg.norm(a[:, None, :2] - b[None, :, :2], axis=2)
    i, j = linear_sum_assignment(cost)
    return [(int(x), int(y)) for x, y in zip(i, j) if cost[x, y] <= gate]


def evaluate(rows, gate=.6, radius=.2):
    truth = defaultdict(list)
    for row in rows:
        if row['type'] == 'truth' and row.get('frame') == 'world':
            truth[row['id']].append((row['stamp'], row['position']))
    indexed = {}
    for ident, values in truth.items():
        values.sort(key=lambda v: v[0])
        ts = np.array([v[0] for v in values])
        keep = np.r_[True, np.diff(ts) > 0]
        indexed[ident] = (ts[keep], np.array([v[1] for v in values])[keep])
    raw_errors, raw_radius, radial, nees, track_errors = [], [], [], [], []
    expected = hits = false_detections = raw_frames = invalid_scenes = 0
    misses = defaultdict(list)
    visibility_stats = defaultdict(lambda: {'expected': 0, 'matched': 0})
    scene_frames = 0
    for row in rows:
        if row['type'] not in ('raw', 'scene'):
            continue
        stamp = row.get('stamp')
        if stamp is None:
            continue
        ids, states = [], []
        for ident, samples in indexed.items():
            state = truth_at(samples, stamp)
            if state is not None:
                ids.append(ident); states.append(state)
        if row['type'] == 'raw':
            raw_frames += 1
            sensor = np.asarray(row['sensor_world'])
            selected = [k for k, state in enumerate(states) if .4 <= np.linalg.norm(state[:2]-sensor) <= 8.]
            ids = [ids[k] for k in selected]; states = [states[k] for k in selected]
            obs = row['circles']
            pairs = matches(states, obs, gate)
            expected += len(states); hits += len(pairs); false_detections += len(obs)-len(pairs)
            associated = {i: j for i, j in pairs}
            for i, ident in enumerate(ids):
                offset = states[i][:2] - sensor
                distance = float(np.linalg.norm(offset))
                bearing = math.atan2(offset[1], offset[0])
                width = math.asin(min(1., radius / distance))
                visibility = 'clear'
                for other_i, other in enumerate(states):
                    if other_i == i:
                        continue
                    other_offset = other[:2] - sensor
                    other_distance = float(np.linalg.norm(other_offset))
                    if other_distance >= distance:
                        continue
                    other_bearing = math.atan2(other_offset[1], other_offset[0])
                    difference = abs(math.atan2(math.sin(bearing-other_bearing), math.cos(bearing-other_bearing)))
                    other_width = math.asin(min(1., radius / other_distance))
                    if difference + width <= other_width:
                        visibility = 'fully_occluded_ideal_circles'
                        break
                    if difference < width + other_width:
                        visibility = 'partially_occluded_ideal_circles'
                visibility_stats[visibility]['expected'] += 1
                visibility_stats[visibility]['matched'] += i in associated
                misses[ident].append((stamp, i not in associated))
                if i in associated:
                    circle = obs[associated[i]]
                    e = np.asarray(circle[:2])-states[i][:2]
                    raw_errors.append(e); raw_radius.append(circle[3]-radius)
                    radial.append(float(np.linalg.norm(e)))
        else:
            scene_frames += 1
            if not row.get('valid'):
                invalid_scenes += 1
                continue
            obs = row.get('obstacles', [])
            pairs = matches(states, [o['mean'] for o in obs], gate)
            for i, j in pairs:
                err = np.asarray(obs[j]['mean'])-states[i]
                cov = np.asarray(obs[j]['covariance'])
                if cov.shape == (4, 4) and np.isfinite(cov).all():
                    try:
                        v = float(err @ np.linalg.solve(cov, err))
                        if np.isfinite(v) and v >= 0:
                            nees.append(v); track_errors.append(err.tolist())
                    except np.linalg.LinAlgError:
                        pass
    runs = []
    for seq in misses.values():
        start = last = None
        for stamp, missing in seq:
            if missing:
                if start is None: start = stamp
                last = stamp
            elif start is not None:
                # The exact start/end of a missed interval lies between scans.
                runs.append(max(0., stamp-start)); start = last = None
        if start is not None: runs.append(max(0., last-start))
    e = np.asarray(raw_errors).reshape(-1, 2)
    n = np.asarray(nees)
    return {'truth_samples': {k: len(v[0]) for k, v in indexed.items()},
            'raw_frames': raw_frames, 'expected_targets': expected, 'matched_targets': hits,
            'detection_rate': hits/expected if expected else None,
            'visibility_breakdown': dict(visibility_stats),
            'unmatched_detections': false_detections,
            'miss_run_count': len(runs), 'longest_miss_observed_s': max(runs, default=0.),
            'raw_position_rmse_m': float(np.sqrt(np.mean(np.square(radial)))) if radial else None,
            'raw_error_bias_xy_m': e.mean(axis=0).tolist() if len(e) else None,
            'raw_error_std_xy_m': e.std(axis=0, ddof=1).tolist() if len(e)>1 else None,
            'raw_radius_bias_mean_m': float(np.mean(raw_radius)) if raw_radius else None,
            'scene_frames': scene_frames, 'invalid_scene_frames': invalid_scenes,
            'nees_4d_samples': len(n), 'nees_4d_mean': float(n.mean()) if len(n) else None,
            'nees_4d_95_percent_coverage': float(np.mean(n <= chi2.ppf(.95, 4))) if len(n) else None,
            'assumptions': {'association_gate_m': gate, 'truth_velocity_window_s': .15,
                            'maximum_truth_gap_s': .12, 'nominal_radius_m': radius,
                            'visibility': 'ideal circular cylinders only; excludes walls, robot body and ray discretization',
                            'nees': 'empirical coverage, dependent samples; truth velocity is numerical differentiation'}}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input'); parser.add_argument('--output', required=True)
    args = parser.parse_args()
    rows = [json.loads(line) for line in Path(args.input).read_text().splitlines()]
    result = evaluate(rows)
    Path(args.output).write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__': main()
