"""Separate odometry, state validity, plan expiry and execution evidence."""
import collections
import csv
import json
import math
from pathlib import Path
import numpy as np

OUT = Path(__file__).resolve().parent
SCENARIOS = {'round3_02': (.2, 0.), 'round3_straight_1m': (1., 0.),
             'round3_turn90': (.5, 0.), 'round3_turn180': (.5, 0.)}


def main():
    report = {}
    for name, goal in SCENARIOS.items():
        p = OUT / name
        trace = [json.loads(s) for s in (p/'controller.jsonl').read_text().splitlines()]
        odom = list(csv.DictReader((p/'odom.csv').open()))
        events = [json.loads(s) for s in (p/'boundary.jsonl').read_text().splitlines()]
        req = [r['state_stamp'] for r in trace if r['event']=='request']
        ticks = [r for r in trace if r['event']=='tick']
        goal_row = next((r for r in trace if r['event']=='goal_reached'), None)
        preg = [r for r in ticks if goal_row is None or r['steady'] < goal_row['steady']]
        fresh = [r['state_fresh'] for r in preg if 'state_fresh' in r]
        odom_received = [r for r in trace if r['event']=='odom_received']
        state_invalid = [r for r in trace if r['event']=='state_invalid']
        results = [r for r in trace if r['event']=='result']
        forward, negative, obvious, concordant, invalid_dt = [], 0, 0, 0, 0
        for a, b in zip(odom, odom[1:]):
            dt = float(b['stamp'])-float(a['stamp'])
            if not 0 < dt <= .2:
                invalid_dt += 1
                continue
            yaw = float(b['yaw'])
            estimated = ((float(b['x'])-float(a['x']))*math.cos(yaw) +
                         (float(b['y'])-float(a['y']))*math.sin(yaw))/dt
            actual = float(b['vx'])*math.cos(yaw) + float(b['vy'])*math.sin(yaw)
            if actual >= .005:
                forward.append(actual)
            if -.0005 <= estimated < 0:
                negative += 1
            if estimated < -.0005:
                obvious += 1
                if actual < -.0005:
                    concordant += 1
        active = [r for r in events if r['wheel_enabled']]
        transitions = [r for r in events if r['event']=='boundary_transition']
        active_t = stopped_t = 0.
        for a,b in zip(transitions,transitions[1:]):
            d = b['sim']-a['sim']
            if d >= 0:
                if a['gate_active']:
                    active_t += d
                else:
                    stopped_t += d
        last = odom[-1]
        bearing = math.atan2(goal[1]-float(last['y']), goal[0]-float(last['x']))
        heading = bearing-float(last['yaw'])
        seq = [r['event_seq'] for r in events]
        report[name] = {
            'duration_to_goal_sim_s': goal_row['ros']-float(odom[0]['stamp']) if goal_row else None,
            'state_fresh_before_goal': {'n': len(fresh), 'fraction': sum(fresh)/len(fresh) if fresh else None},
            'state_invalid': {'count': len(state_invalid),
                              'reasons': dict(collections.Counter(r['reason'] for r in state_invalid)),
                              'times_ros': [r['ros'] for r in state_invalid]},
            'odom_received_at_least_100ms_old': sum(r['ros']-r['stamp'] >= .1 for r in odom_received),
            'odom_invalid_intervals': invalid_dt,
            'raw_velocity_difference': {'near_zero_negative': negative,
                                        'less_than_minus_0_0005': obvious,
                                        'also_reverse_by_odom_twist': concordant},
            'moving_true_forward_mps': {'count':len(forward), 'min':min(forward),
                                        'median':float(np.median(forward)),
                                        'p95':float(np.percentile(forward,95)), 'max':max(forward)} if forward else None,
            'plan_expiry_tick_count': sum(r['reason']=='plan expiry guard' for r in ticks),
            'plan_expiry_result_rejections': sum(not r['accepted'] and 'plan_expired' in r['reason'] for r in results),
            'watchdog_stop_reasons': dict(collections.Counter(r['reason'] for r in trace if r['event']=='watchdog_stop')),
            'request_interval_median_s': float(np.median(np.diff(req))) if len(req)>1 else None,
            'boundary_transition_active_fraction': active_t/(active_t+stopped_t) if active_t+stopped_t else None,
            'boundary_transition_observed_s': active_t+stopped_t,
            'expired_wheel_target_events': sum(r['sim']>=r['expires'] for r in active),
            'boundary_event_sequence_gaps': sum(b != a+1 for a,b in zip(seq,seq[1:])),
            'heading_error_to_goal_bearing_rad': math.atan2(math.sin(heading),math.cos(heading)),
            'first_stamp': float(odom[0]['stamp']), 'last_stamp':float(last['stamp'])}
    (OUT/'trial_diagnostics.json').write_text(json.dumps(report,indent=2)+'\n')
    for name, data in report.items():
        compact = dict(data)
        compact['state_invalid'] = {k:v for k,v in compact['state_invalid'].items() if k!='times_ros'}
        print(name, json.dumps(compact))


if __name__ == '__main__':
    main()
