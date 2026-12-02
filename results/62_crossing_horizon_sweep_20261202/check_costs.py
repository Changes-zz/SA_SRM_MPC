#!/usr/bin/env python3
"""Cross-check every controller result and extract per-frame crossing costs."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

from prepare_experiment import ROOT, write_json

sys.path.insert(0, str(ROOT))
from mpc.mpc_objective import control_cost, goal_cost

TERMS = ('total_cost', 'goal_cost', 'control_cost', 'risk_cost', 'weighted_risk_cost',
         'slack_cost', 'dynamic_slack_cost', 'static_slack_cost')
TERMINAL = ('theta_end', 'sigma_end', 'clearance_end')
TOLERANCES = dict(total_identity=1e-8, weighted_risk=1e-8, slack_split=1e-8,
                  goal_recalculation=1e-6, control_recalculation=1e-6)
FALLBACKS = ('budget_candidate', 'escape_candidate')
REJECTION_ACTIONS = ('result_rejection_stop', 'scene_changed_stop', 'completed_solve_late',
                     'replacement_skipped', 'worker_recovery_started', 'worker_recovery_wait',
                     'solver_failure_stop', 'safety_guard_stop', 'failed_replacement_retained',
                     'old_goal_result_discarded')
ZERO_ACTIONS = ('result_rejection_stop', 'watchdog_stop', 'scene_changed_stop', 'solver_failure_stop',
                'safety_guard_stop')


def check_frame(result, request, steps, dt, weights, risk_weight):
    for term in TERMS:
        value = result[term]
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f'Invalid {term}: {value!r}')
    for term in TERMINAL:
        values = np.asarray(result[term], dtype=float)
        if values.shape != (len(request['obstacles']),) or not np.isfinite(values).all():
            raise ValueError(f'Invalid terminal obstacle values for {term}')
    for field in ('solver_success', 'solver_accepted', 'accepted'):
        if type(result[field]) is not bool:
            raise ValueError(f'Invalid {field}: {result[field]!r}')
    for field in ('solver_elapsed', 'elapsed', 'end_to_end'):
        if not math.isfinite(result[field]) or result[field] < 0:
            raise ValueError(f'Invalid {field}: {result[field]!r}')

    states = np.asarray(result['predicted'], dtype=float)
    if states.shape != (steps+1, 4) or not np.isfinite(states).all():
        raise ValueError(f'Expected {steps+1} finite predicted [x, y, yaw, v] states')
    if not np.allclose(states[0], request['state'], rtol=0., atol=1e-12):
        raise ValueError('Prediction starts from a different request state')
    controls = np.diff(states[:, [3, 2]], axis=0)/dt
    logged_controls = np.asarray(result['controls'], dtype=float)
    if (logged_controls.ndim != 2 or logged_controls.shape[1] != 2 or
            not 0 < len(logged_controls) <= steps or
            not np.allclose(controls[:len(logged_controls)], logged_controls, rtol=0., atol=1e-10)):
        raise ValueError('Euler-reconstructed executable prefix differs from logged controls')
    goal = goal_cost(states, request['goal'], weights['goal_weight'])
    control = control_cost(controls, request['previous'], weights['control_diagonal'],
                           weights['change_diagonal'])
    return {
        'total_identity': abs(sum(result[k] for k in ('goal_cost', 'control_cost', 'weighted_risk_cost',
                                                      'slack_cost'))-result['total_cost']),
        'weighted_risk': abs(risk_weight*result['risk_cost']-result['weighted_risk_cost']),
        'slack_split': abs(result['dynamic_slack_cost']+result['static_slack_cost']-result['slack_cost']),
        'goal_recalculation': abs(goal-result['goal_cost']),
        'control_recalculation': abs(control-result['control_cost']),
    }


def latency(values):
    data = 1000.*np.asarray(values)
    return {'p50': float(np.median(data)), 'p95': float(np.percentile(data, 95)),
            'max': float(data.max())}


def cadence(frames, time_field):
    span = frames[-1][time_field]-frames[0][time_field] if len(frames) > 1 else 0.
    return (len(frames)-1)/span if span > 0 else None


def audit_rejections(trace, rejected):
    actions = {event.get('plan_id') for event in trace if event['event'] in REJECTION_ACTIONS}
    rejected_ids = {frame['plan_id'] for frame in rejected}
    dispatched = set()
    stopped = False
    unhandled = set()
    for event in trace:
        name = event['event']
        if name in ('tick', 'plan_handoff'):
            stopped = event['v'] == event['omega'] == 0.
            if name == 'plan_handoff':
                dispatched.add(event['plan_id'])
        elif name in ZERO_ACTIONS:
            stopped = True
        elif name == 'result' and event['plan_id'] in rejected_ids:
            if event['plan_id'] not in actions and not stopped:
                unhandled.add(event['plan_id'])
    return sorted(unhandled | (dispatched & rejected_ids))


def verify(trial_dir):
    trial = json.loads((trial_dir/'trial.json').read_text())
    audit = json.loads((trial_dir/'summary.json').read_text())
    mpc = yaml.safe_load((trial_dir/'mpc_config.yaml').read_text())
    integration = yaml.safe_load((trial_dir/'mpc_integration_config.yaml').read_text())
    steps, dt = mpc['model']['horizon'], mpc['model']['dt']
    if (steps != trial['horizon'] or steps != integration['model']['horizon'] or
            dt != trial['dt'] or dt != integration['model']['dt'] or dt not in (.1, .2)):
        raise ValueError('Recorded experiment metadata and MPC configurations disagree')

    with (trial_dir/'controller.jsonl').open() as stream:
        trace = [json.loads(line) for line in stream]
    if not trace or trace[-1]['event'] != 'trace_end' or trace[-1].get('dropped') != 0:
        raise ValueError('Trace did not close cleanly with zero dropped events')
    requests, frames, ids, errors = {}, [], set(), []
    maximum = dict.fromkeys(TOLERANCES, 0.)
    for event in trace:
        typ = event['event']
        if typ == 'request':
            plan_id = event['plan_id']
            if plan_id in requests:
                raise ValueError(f'Duplicate request plan_id {plan_id}')
            requests[plan_id] = event
        elif typ == 'result':
            plan_id = event['plan_id']
            frames.append(event)
            if plan_id in ids:
                raise ValueError(f'Duplicate result plan_id {plan_id}')
            ids.add(plan_id)
            try:
                error = check_frame(event, requests[plan_id], steps, dt, mpc['cost'], integration['risk']['weight'])
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                errors.append(f'Plan {plan_id}: {exc}')
                continue
            for check, value in error.items():
                maximum[check] = max(maximum[check], value)
                if value >= TOLERANCES[check]:
                    errors.append(f'Plan {plan_id}: {check} error {value:.12g}')
    if not frames:
        raise ValueError('No result events')
    if errors:
        raise ValueError(f'{len(errors)} cost/trace errors across {len(frames)} result events\n'
                         + '\n'.join(errors[:20]))

    accepted = [r for r in frames if r['accepted']]
    motions = [r for r in accepted if r['control_outcome'] == 'motion_plan']
    rejected = [r for r in frames if not r['accepted']]
    events = Counter(row['event'] for row in trace)
    unhandled = audit_rejections(trace, rejected)
    final_dynamic = next((r for r in reversed(frames) if r['theta_end']), None)
    costs = {}
    for name in TERMS:
        values = [r[name] for r in frames]
        mean, peak = math.fsum(values)/len(values), max(values)
        costs[name] = {'mean': mean, 'max': peak, 'mean_per_step': mean/steps, 'max_per_step': peak/steps}
    report = {
        'frames': len(frames), 'requests': len(requests), 'unmatched_request_plan_ids': sorted(requests.keys()-ids),
        'accepted': len(accepted), 'accepted_rate': len(accepted)/len(frames),
        'solver_success': sum(r['solver_success'] for r in frames),
        'solver_success_rate': sum(r['solver_success'] for r in frames)/len(frames),
        'status_counts': dict(sorted(Counter(r['status'] for r in frames).items())),
        'fallback_counts': {name: sum(r['fallback_reason'] == name for r in frames) for name in FALLBACKS},
        'rejection_reasons': dict(Counter(r['reason'] for r in rejected)),
        'rejection_events': {name: events[name] for name in REJECTION_ACTIONS},
        'unhandled_rejection_plan_ids': unhandled,
        'paced_stopped_handoffs': events['paced_stopped_handoff'],
        'worker_faults': sum(r['status'] < 0 for r in frames),
        'solver_ms': latency([r['solver_elapsed'] for r in frames]),
        'worker_ms': latency([r['elapsed'] for r in frames]),
        'end_to_end_ms': latency([r['end_to_end'] for r in frames]),
        'replan_hz': {'sim': cadence(motions, 'ros'), 'wall': cadence(motions, 'steady')},
        'goal_reached': audit['goal_reached'], 'arrival_sim_s': audit['goal_stamp'],
        'last_truth_goal_distance_m': audit['last_goal_distance_m'],
        'goal_position_tolerance_m': mpc['simulation']['position_tolerance'],
        'truth_within_goal_tolerance': (
            audit['last_goal_distance_m'] is not None and
            audit['last_goal_distance_m'] <= mpc['simulation']['position_tolerance']),
        'min_cylinder_clearance_m': audit['dynamic_gap_estimate_m']['r3_a'],
        'min_wall_clearance_m': audit['minimum_wall_gap_estimate_m'],
        'steps': steps, 'costs': costs, 'max_absolute_errors': maximum,
        'tolerances': TOLERANCES, 'cost_identity_pass_rate': 1.,
        'last_result_terminal': {key: frames[-1][key] for key in TERMINAL},
        'last_dynamic_result_terminal': ({'plan_id': final_dynamic['plan_id'], 'ros': final_dynamic['ros'],
                                          **{key: final_dynamic[key] for key in TERMINAL}}
                                         if final_dynamic else None),
    }
    columns = ['plan_id', 'ros', 'steady', 'accepted', 'solver_success', 'status', 'fallback_reason',
               'control_outcome', 'elapsed', 'solver_elapsed', *TERMS, *(k+'_per_step' for k in TERMS), *TERMINAL]
    with (trial_dir/'cost_frames.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in frames:
            values = {key: row[key] for key in columns if key in row}
            values.update({key+'_per_step': row[key]/steps for key in TERMS})
            values.update({key: json.dumps(row[key], separators=(',', ':')) for key in TERMINAL})
            writer.writerow(values)
    write_json(trial_dir/'cost_verification.json', report)
    if unhandled:
        raise ValueError(f'Rejected plans without a recorded stop, hold, or discard: {unhandled}')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial_dir', type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(verify(args.trial_dir), indent=2, allow_nan=False))
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.exit(1, f'Cost verification failed: {exc}\n')


if __name__ == '__main__':
    main()
