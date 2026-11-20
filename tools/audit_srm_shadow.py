"""Replay shadow risk from the saved predictions, seeds and Stage 4 config."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.settings import load_config
from risk.monte_carlo import prepare_risk_context, evaluate_candidate


def audit(path):
    rows = [json.loads(line) for line in Path(path).read_text().splitlines()]
    start = next(row for row in rows if row['event'] == 'started')
    for name, expected in start['config_sha256'].items():
        if hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != expected:
            raise ValueError('configuration differs from shadow trace: ' + name)
    config = load_config(ROOT/'integration_config.yaml')
    checks = []
    for row in rows:
        if row['event'] != 'result' or 'predictions' not in row:
            continue
        predictions = [{k: np.asarray(v) for k, v in p.items()} for p in row['predictions']]
        context = prepare_risk_context(predictions, config['model']['sample_count'],
            np.random.default_rng(row['request']['seed']),
            **{k: config['risk'][k] for k in ('theta_min', 'theta_max', 'sigma_ref')})
        states = np.asarray(row['states'])[1:]
        velocities = states[:, 3, None] * np.column_stack((np.cos(states[:, 2]), np.sin(states[:, 2])))
        result = evaluate_candidate(states[:, :2], velocities, context, config['loss'])
        checks.append({'plan_id': row['request']['plan_id'],
                       'risk_absolute_error': abs(result['total_risk'] - row['risk_cost']),
                       'theta_max_error': float(np.max(np.abs(context.theta - row['theta'])))})
    return {'count': len(checks), 'max_risk_error': max((r['risk_absolute_error'] for r in checks), default=None),
            'max_theta_error': max((r['theta_max_error'] for r in checks), default=None), 'checks': checks}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('trace')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    result = audit(args.trace)
    with open(args.output, 'x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'checks'}, indent=2))
