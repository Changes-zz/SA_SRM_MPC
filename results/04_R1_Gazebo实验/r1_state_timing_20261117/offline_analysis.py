"""Measure original Gazebo odometry and replay the existing state adapter."""
import collections
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'sa_srm_mpc_ros'))
from sa_srm_mpc_ros.core import StateAdapter  # noqa: E402


def summary(values):
    if not values:
        return {'n': 0}
    v = np.asarray(values, dtype=float)
    return {'n': len(v), 'min': float(v.min()), 'p01': float(np.percentile(v, 1)),
            'p05': float(np.percentile(v, 5)), 'median': float(np.median(v)),
            'p95': float(np.percentile(v, 95)), 'p99': float(np.percentile(v, 99)), 'max': float(v.max())}


def run(name):
    p = ROOT / 'results/r1_r2_20261117' / name
    odom = list(csv.DictReader((p / 'odom.csv').open()))
    trace = [json.loads(s) for s in (p / 'controller.jsonl').read_text().splitlines()]
    signals = {'static_forward_estimate_mps': [], 'moving_forward_estimate_mps': [],
               'static_true_forward_mps': [], 'moving_true_forward_mps': [],
               'odom_stamp_interval_s': [], 'control_wall_interval_s': [],
               'odom_delivery_ros_age_s': [], 'state_ros_age_s': []}
    violations = []
    static_locked = []
    start_stamp = float(odom[0]['stamp'])
    for a, b in zip(odom, odom[1:]):
        dt = float(b['stamp']) - float(a['stamp'])
        signals['odom_stamp_interval_s'].append(dt)
        if not 0 < dt <= .2:
            continue
        yaw = float(b['yaw'])
        estimated = ((float(b['x'])-float(a['x']))*math.cos(yaw) +
                     (float(b['y'])-float(a['y']))*math.sin(yaw))/dt
        true_forward = float(b['vx'])*math.cos(yaw) + float(b['vy'])*math.sin(yaw)
        speed = float(b['speed'])
        if speed <= .001:
            signals['static_forward_estimate_mps'].append(estimated)
            signals['static_true_forward_mps'].append(true_forward)
        elif true_forward >= .005:
            signals['moving_forward_estimate_mps'].append(estimated)
            signals['moving_true_forward_mps'].append(true_forward)
        if 'dry' in name and float(b['stamp'])-start_stamp >= 1. and speed <= .001:
            static_locked.append(estimated)
        if estimated < 0:
            violations.append((float(b['stamp']), estimated, speed))
    ticks = [r for r in trace if r['event'] == 'tick']
    for a, b in zip(ticks, ticks[1:]):
        signals['control_wall_interval_s'].append(b['steady']-a['steady'])
    signals['odom_delivery_ros_age_s'] = [r['ros']-r['stamp'] for r in trace if r['event']=='odom_received']
    signals['state_ros_age_s'] = [r['ros']-r['stamp'] for r in trace if r['event']=='state']
    reasons = collections.Counter(r.get('reason') for r in ticks)
    zero_reasons = collections.Counter(r.get('reason') for r in ticks if r.get('v') == 0 and r.get('omega') == 0)
    stops = collections.Counter(r.get('reason') for r in trace if r['event']=='watchdog_stop')
    rejects = collections.Counter(r.get('reason') for r in trace if r['event']=='result' and not r['accepted'])
    invalid = [r for r in trace if r['event']=='state_invalid']
    no_odom_samples = sum(r['ros']-r['stamp'] >= .1 for r in trace if r['event']=='odom_received')

    adapter = StateAdapter()
    replay = collections.Counter()
    for row in odom:
        yaw = float(row['yaw'])
        try:
            state = adapter.update(float(row['stamp']), float(row['steady']), 'world', 'base_link',
                                   float(row['x']), float(row['y']), 0., 0.,
                                   math.sin(yaw/2), math.cos(yaw/2))
            replay['state' if state else 'waiting_second_sample'] += 1
        except ValueError as exc:
            replay[str(exc)] += 1
    return {'input': name, 'duration_sim_s': float(odom[-1]['stamp'])-float(odom[0]['stamp']),
            'signals': {k: summary(v) for k,v in signals.items()},
            'negative_forward_raw': summary([x[1] for x in violations]),
            'locked_zero_wheel_stable_forward_mps': summary(static_locked),
            'negative_forward_times_sim_s': [round(x[0], 3) for x in violations],
            'negative_at_small_magnitude': sum(-.0005 <= x[1] < 0 for x in violations),
            'invalid_times_ros_s': [r['ros'] for r in invalid],
            'tick_reasons': dict(reasons), 'zero_tick_reasons': dict(zero_reasons),
            'watchdog_stop_reasons': dict(stops), 'rejected_result_reasons': dict(rejects),
            'odom_receipts_at_least_100ms_old_ros': no_odom_samples,
            'replay_adapter': dict(replay)}


if __name__ == '__main__':
    names = ('a_nonzero_dry_retry', 'b2_timing_dry', 'b1_straight_02_domain_retry',
             'b1_straight_02_timing', 'b2_straight_02')
    result = {name: run(name) for name in names}
    out = Path(__file__).with_name('offline_metrics.json')
    out.write_text(json.dumps(result, indent=2) + '\n')
    for name, values in result.items():
        print(name)
        for key in ('static_forward_estimate_mps', 'moving_forward_estimate_mps',
                    'odom_stamp_interval_s', 'control_wall_interval_s', 'odom_delivery_ros_age_s'):
            print(key, values['signals'][key])
        for key in ('replay_adapter','tick_reasons','zero_tick_reasons','watchdog_stop_reasons',
                    'rejected_result_reasons','odom_receipts_at_least_100ms_old_ros'):
            print(key, values[key])
        print('locked_zero_wheel_stable_forward_mps', values['locked_zero_wheel_stable_forward_mps'])
