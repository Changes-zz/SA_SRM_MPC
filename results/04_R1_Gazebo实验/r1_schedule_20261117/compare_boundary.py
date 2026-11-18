"""Compare before/after at the driver boundary, including pre-goal exposure."""
import collections
import csv
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / 'r1_state_timing_20261117' / 'round3_02'


def examine(path, window=None):
    events = [json.loads(s) for s in (path / 'boundary.jsonl').open()]
    trace = [json.loads(s) for s in (path / 'controller.jsonl').open()]
    first = next(e['sim'] for e in events if e['event'] == 'boundary_transition' and e['gate_active'])
    last = events[-1]['sim'] if window is None else min(first + window, events[-1]['sim'])
    transitions = [e for e in events if e['event'] == 'boundary_transition' and first <= e['sim'] <= last]
    active = total = 0.
    for i, e in enumerate(transitions):
        end = transitions[i+1]['sim'] if i+1 < len(transitions) else last
        duration = max(0., end - e['sim'])
        total += duration
        if e['gate_active']:
            active += duration
    expiry = [e for e in transitions if e['reason'] == 'expired']
    accepted = [t for t in trace if t['event'] == 'result' and t.get('accepted')]
    ready = sum(any(t['plan_id'] > e['plan'] and e['emitted_ros'] <= t['ros'] < e['expires']
                    for t in accepted) for e in expiry)
    expiry_details = []
    for e in expiry:
        candidates = [t for t in accepted if t['plan_id'] > e['plan'] and
                      e['emitted_ros'] <= t['ros'] < e['expires']]
        replacement = min(candidates, key=lambda t: t['ros']) if candidates else None
        expiry_details.append({'event_seq': e['event_seq'], 'sim': e['sim'],
                               'plan_id': e['plan'], 'expiry': e['expires'],
                               'classification': 'replacement accepted in controller before deadline'
                                   if replacement else 'no observed accepted replacement before deadline',
                               'replacement_id': replacement['plan_id'] if replacement else None,
                               'replacement_ros': replacement['ros'] if replacement else None})
    seq = [e['event_seq'] for e in events]
    odom = list(csv.DictReader((path / 'odom.csv').open()))
    return {
        'window_start_sim': first, 'window_end_sim': last, 'duration_sim_s': total,
        'boundary_active_fraction': active / total if total else None,
        'boundary_expiry_count': len(expiry),
        'boundary_expiry_per_sim_min': len(expiry) / total * 60 if total else None,
        'expired_with_new_result_already_accepted': ready,
        'expired_without_proven_accepted_replacement': len(expiry) - ready,
        'expiry_details': expiry_details,
        'boundary_receive_reasons': dict(collections.Counter(e['reason'] for e in events
            if e['event'] == 'receive' and first <= e['sim'] <= last)),
        'expired_wheel_events': sum(e['wheel_enabled'] and e['sim'] >= e['expires'] for e in events),
        'event_sequence_gaps': sum(b != a+1 for a, b in zip(seq, seq[1:])),
        'max_observer_delivery_delay_s': max(e['observer_steady']-e['steady'] for e in events),
        'last_boundary': events[-1],
        'last_odom': odom[-1],
        'note': 'Results and boundary are different streams; the ready classification uses event timestamps, not arrival order.'
    }


if __name__ == '__main__':
    data = {'before_full': examine(BASE), 'after_full': examine(HERE / 'straight_02'),
            'before_first_12s': examine(BASE, 12.), 'after_first_12s': examine(HERE / 'straight_02', 12.)}
    (HERE / 'boundary_comparison.json').write_text(json.dumps(data, indent=2) + '\n')
    for name, row in data.items():
        print(name, {k: row[k] for k in ('duration_sim_s', 'boundary_active_fraction', 'boundary_expiry_count',
              'boundary_expiry_per_sim_min', 'expired_with_new_result_already_accepted',
              'expired_without_proven_accepted_replacement', 'expired_wheel_events', 'event_sequence_gaps')})
