"""Correlate shadow timing with R1 requests and independently received odometry."""
import argparse
import collections
import json
import statistics
from pathlib import Path


def stats(values):
    values = sorted(values)
    return ({'n': len(values), 'min': values[0], 'median': statistics.median(values),
             'max': values[-1]} if values else None)


def analyze(shadow, controller):
    records = [json.loads(line) for line in Path(shadow).read_text().splitlines()]
    controls = [json.loads(line) for line in Path(controller).read_text().splitlines()]
    requests = {r['plan_id']: r for r in controls if r['event'] == 'request'}
    odom = [r for r in controls if r['event'] == 'odom_received']
    cases = []
    for r in records:
        if r['event'] != 'result' or r.get('state_still_fresh', True):
            continue
        request = r['request']
        source = requests.get(request['plan_id'])
        row = {'plan_id': request['plan_id'], 'state_age_sim_s': r['completed_ros']-request['stamp'],
               'request_age_sim_s': source['ros']-request['stamp'] if source else None,
               'end_to_end_steady_s': r['end_to_end'], 'solve_steady_s': r.get('solve_seconds'),
               'newer_odom_received': sum(request['stamp'] < x['stamp'] <= r['completed_ros'] and
                                          x['steady'] <= r['steady'] for x in odom),
               'accepted': r['accepted'], 'fallback_reason': r.get('fallback_reason')}
        if 'worker_started_steady' in r:
            row.update(state_receive_to_publish_s=request['input_published_steady']-request['state_received_steady'],
                input_ros_delivery_s=r['input_received_steady']-request['input_published_steady'],
                worker_pre_start_s=r['worker_started_steady']-r['input_received_steady'],
                worker_total_s=r['worker_finished_steady']-r['worker_started_steady'],
                result_poll_s=r['steady']-r['worker_finished_steady'])
        else:
            row['unresolved_non_solve_s'] = r['end_to_end']-r.get('solve_seconds', 0.)
        cases.append(row)
    keys = ('state_age_sim_s', 'request_age_sim_s', 'end_to_end_steady_s', 'solve_steady_s',
            'state_receive_to_publish_s', 'input_ros_delivery_s', 'worker_pre_start_s',
            'worker_total_s', 'result_poll_s', 'unresolved_non_solve_s')
    return {'stale_count': len(cases), 'with_newer_odometry': sum(x['newer_odom_received'] > 0 for x in cases),
            'fallback_reasons': dict(collections.Counter(x['fallback_reason'] for x in cases)),
            'statistics': {k: stats([x[k] for x in cases if x.get(k) is not None]) for k in keys}, 'cases': cases}


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('shadow'); p.add_argument('controller'); p.add_argument('--output', required=True)
    a = p.parse_args()
    result = analyze(a.shadow, a.controller)
    with open(a.output, 'x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'cases'}, indent=2))
