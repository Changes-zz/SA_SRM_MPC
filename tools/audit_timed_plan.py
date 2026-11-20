"""Audit original plan deadlines against recorded commands and wheel events."""
import argparse
import collections
import csv
import json
from pathlib import Path


def audit(directory):
    directory = Path(directory)
    records = [json.loads(line) for line in (directory / 'controller.jsonl').read_text().splitlines()]
    plans = {r['plan_id']: r for r in records if r['event'] == 'result' and r['accepted']}
    commands = list(csv.DictReader((directory / 'commands.csv').open()))
    events = [json.loads(line) for line in (directory / 'boundary.jsonl').read_text().splitlines()]
    violations = []
    for row in commands:
        if float(row['v']) == 0 and float(row['omega']) == 0:
            continue
        plan = plans.get(int(float(row['plan'])))
        if (plan is None or float(row['stamp']) < plan['state_stamp'] - 1e-9 or
                float(row['expiry']) > plan['expires'] + 1e-9 or
                abs(float(row['expiry']) - float(row['stamp']) - .1) > 1e-8):
            violations.append({'kind': 'command', 'row': row})
    for e in events:
        if not e.get('wheel_enabled'):
            continue
        plan = plans.get(e['plan'])
        if plan is None or e['sim'] >= plan['expires'] or e['expires'] > plan['expires'] + 1e-9:
            violations.append({'kind': 'wheel', 'event_seq': e['event_seq'], 'plan': e['plan']})
    ticks = [r for r in records if r['event'] == 'tick']
    goal_times = [r['ros'] for r in records if r['event'] == 'goal_reached']
    goal = min(goal_times) if goal_times else float('inf')
    drops = []
    previous = None
    for row in commands:
        now, v = float(row['emitted_ros']), float(row['v'])
        if previous and previous[1] > .005 and v == 0 and now < goal:
            drops.append({'ros': now, 'previous_v': previous[1], 'previous_omega': previous[2],
                          'omega': float(row['omega']), 'plan': int(float(row['plan']))})
        previous = now, v, float(row['omega'])
    summary = {'accepted_plans': len(plans),
               'plan_expiry_guards': sum(r.get('reason') == 'plan expiry guard' for r in records),
               'rejected_expired': sum(r['event'] == 'result' and 'plan_expired' in r.get('reason', '') for r in records),
               'zero_speed_drops_before_goal': drops,
               'tick_reasons': dict(collections.Counter(r.get('reason') for r in ticks)),
               'lease_violations': violations}
    (directory / 'timed_plan_audit.json').write_text(json.dumps(summary, indent=2) + '\n')
    return summary


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('directory')
    print(json.dumps(audit(parser.parse_args().directory), indent=2))
