"""Replay saved Gazebo measurements and attribute boundary expiry windows."""
import csv
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np

BASE = Path(__file__).resolve().parents[1] / 'r1_state_timing_20261117'
OUT = Path(__file__).resolve().parent


def summarize(values):
    if not values:
        return None
    a = np.array(values)
    return dict(n=len(a), median=float(np.median(a)), p95_abs=float(np.percentile(abs(a), 95)),
                minimum=float(np.min(a)), maximum=float(np.max(a)))


def analyze(name):
    path = BASE / name
    rows = list(csv.DictReader((path / 'odom.csv').open()))
    all_values = {'stationary': [], 'forward': [], 'turning': []}
    invalid = Counter()
    for a, b in zip(rows, rows[1:]):
        dt = float(b['stamp']) - float(a['stamp'])
        if not 0 < dt <= .2:
            continue
        yaw = float(b['yaw'])
        diff = ((float(b['x'])-float(a['x']))*math.cos(yaw) +
                (float(b['y'])-float(a['y']))*math.sin(yaw))/dt
        direct = float(b['vx'])*math.cos(yaw) + float(b['vy'])*math.sin(yaw)
        omega = abs(float(b['omega']))
        group = 'turning' if omega > .1 else ('stationary' if float(b['speed']) < .001 else 'forward')
        all_values[group].append((diff, direct))
        for key, v in [('difference', diff), ('direct', direct)]:
            if v < -.0005:
                invalid[key] += 1
    obs = {}
    for key, pairs in all_values.items():
        obs[key] = {k: summarize([p[i] if i < 2 else p[0]-p[1] for p in pairs])
                    for i, k in enumerate(('difference', 'direct', 'difference_minus_direct'))}
    events = [json.loads(s) for s in (path / 'boundary.jsonl').open()]
    reasons = Counter((e['event'], e['reason']) for e in events)
    traces = [json.loads(s) for s in (path / 'controller.jsonl').open()]
    accepted = [e for e in traces if e['event'] == 'result' and e.get('accepted')]
    expiries = [e for e in events if e['event'] == 'boundary_transition' and e['reason'] == 'expired']
    replacement_wait = 0
    for e in expiries:
        # Results of a later plan, received before the old execution deadline.
        if any(r['plan_id'] > e['plan'] and e['emitted_ros'] <= r['ros'] < e['expires']
               for r in accepted):
            replacement_wait += 1
    return dict(measurements=obs, reverse_rejections=invalid,
                boundary_counts={f'{k[0]}:{k[1]}': v for k, v in reasons.items()},
                expired_with_new_result_already_accepted=replacement_wait,
                note='Comparison uses instantaneous world-frame ground truth projected onto yaw; not an independent noise-free velocity reference.')


if __name__ == '__main__':
    names = ('round3_02', 'round3_straight_1m', 'round3_turn90', 'round3_turn180')
    result = {n: analyze(n) for n in names}
    (OUT / 'offline_comparison.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
