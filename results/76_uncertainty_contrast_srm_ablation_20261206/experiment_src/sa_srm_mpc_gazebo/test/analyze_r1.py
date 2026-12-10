"""Summarize a saved R1 episode and compare accepted 0.1 s predictions."""
import argparse
import csv
import collections
import json
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('episode')
    args = parser.parse_args()
    out = Path(args.episode)
    odom = list(csv.DictReader((out/'odom.csv').open()))
    cmds = list(csv.DictReader((out/'commands.csv').open()))
    trace = [json.loads(s) for s in (out/'controller.jsonl').read_text().splitlines()]
    results = [r for r in trace if r['event'] == 'result']
    accepted = [r for r in results if r['accepted']]
    states = np.array([[float(r[k]) for k in ('stamp','x','y','yaw','vx','vy','speed')] for r in odom])
    stamps = states[:, 0]
    errors = []
    for r in accepted:
        if len(r.get('predicted', [])) < 2:
            continue
        target = r['state_stamp'] + .1
        index = int(np.searchsorted(stamps, target))
        candidates = [i for i in (index-1, index) if 0 <= i < len(stamps)]
        if not candidates:
            continue
        index = min(candidates, key=lambda i: abs(stamps[i]-target))
        if abs(stamps[index]-target) > .025:
            continue
        actual = states[index]
        pred = r['predicted'][1]
        forward = math.cos(actual[3])*actual[4] + math.sin(actual[3])*actual[5]
        errors.append([math.hypot(pred[0]-actual[1], pred[1]-actual[2]),
                       abs(math.atan2(math.sin(pred[2]-actual[3]), math.cos(pred[2]-actual[3]))),
                       abs(pred[3]-forward)])
    def stats(data):
        return dict(n=len(data), mean_ms=float(np.mean(data)*1000),
                    p95_ms=float(np.percentile(data, 95)*1000), p99_ms=float(np.percentile(data, 99)*1000),
                    over_100ms=sum(x > .1 for x in data)) if data else None
    summary = json.loads((out/'summary.json').read_text())
    ticks = [r for r in trace if r['event'] == 'tick']
    state_observed = [r for r in ticks if 'state_fresh' in r]
    summary['plans'] = dict(results=len(results), accepted=len(accepted),
                            requests=sum(r['event'] == 'request' for r in trace),
                            rejected_expired=sum(not r['accepted'] and 'plan_expired' in r['reason'] for r in results),
                            solve=stats([r['elapsed'] for r in results]),
                            end_to_end=stats([r['end_to_end'] for r in results]))
    summary['state_and_zero_commands'] = {
        'ticks': len(ticks),
        'state_fresh_ticks': sum(r['state_fresh'] for r in state_observed),
        'state_fresh_fraction': (sum(r['state_fresh'] for r in state_observed) / len(state_observed)
                                 if state_observed else None),
        'tick_reasons': dict(collections.Counter(r['reason'] for r in ticks)),
        'zero_tick_reasons': dict(collections.Counter(r['reason'] for r in ticks if r['v'] == 0 and r['omega'] == 0)),
        'state_invalid_reasons': dict(collections.Counter(r['reason'] for r in trace if r['event'] == 'state_invalid')),
        'watchdog_stop_reasons': dict(collections.Counter(r['reason'] for r in trace if r['event'] == 'watchdog_stop')),
    }
    if errors:
        e = np.array(errors)
        summary['prediction_error'] = dict(n=len(e), p95_position_m=float(np.percentile(e[:,0],95)),
                                           p95_heading_rad=float(np.percentile(e[:,1],95)),
                                           p95_speed_mps=float(np.percentile(e[:,2],95)))
    (out/'analysis.json').write_text(json.dumps(summary, indent=2) + '\n')
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    axes[0].plot(states[:,1], states[:,2], label='actual')
    stride = max(1, len(accepted)//25)
    for r in accepted[::stride]:
        pred = np.asarray(r.get('predicted', []))
        if pred.ndim == 2 and pred.shape[1] >= 2:
            axes[0].plot(pred[:,0], pred[:,1], color='tab:orange', alpha=.25)
    axes[0].set(xlabel='world x (m)', ylabel='world y (m)', title='Actual and predicted paths')
    axes[0].axis('equal')
    axes[0].grid()
    axes[0].legend()
    first = stamps[0]
    axes[1].plot(stamps-first, states[:,6], label='actual speed')
    ct = [(float(c['emitted_ros'])-first, float(c['v'])) for c in cmds if c['emitted_ros']]
    if ct:
        axes[1].step([v[0] for v in ct], [v[1] for v in ct], where='post', label='command v', alpha=.7)
    axes[1].set(xlabel='simulation time (s)', ylabel='speed (m/s)', title='Actual and commanded speed')
    axes[1].grid()
    axes[1].legend()
    fig.tight_layout()
    fig.savefig(out/'trajectory.png', dpi=150)
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
