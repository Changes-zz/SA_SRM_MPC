#!/usr/bin/env python3
"""Offline model-only head-on experiment; no ROS, timing or hardware model."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.settings import load_config
from integration.solver import IntegratedSolver
from mpc.constraints import project_controls
from mpc.robot_dynamics import step
from prediction.kalman_filter import transition_matrix, acceleration_process_covariance


def simulate(strategy, sampling_seed):
    cfg = load_config(ROOT/'integration_config.yaml')
    cfg['base'].limits['speed'] = [0., .12]
    solver = IntegratedSolver(cfg)
    initial_guess = solver.seed_solver._initial_guess
    state = np.array([0., 0., 0., 0.])
    previous = np.zeros(2)
    dt, n = cfg['model']['dt'], cfg['model']['horizon']
    samples = []
    for cycle in range(180):
        t = cycle*dt
        obstacle = np.array([2.2-.08*t, 0., -.08, 0.])
        covariance = np.diag([.0004, .0004, .0004, .0004])
        means, covs = [], []
        a = transition_matrix(dt)
        for _ in range(n):
            obstacle = a @ obstacle
            covariance = a @ covariance @ a.T + acceleration_process_covariance(dt, .05)
            means.append(obstacle.copy())
            covs.append(covariance.copy())
        obstacle_now = np.array([2.2-.08*t, 0.])
        dist = float(np.linalg.norm(state[:2]-obstacle_now))
        if dist <= .5:
            return {'strategy': strategy, 'seed': sampling_seed, 'end': 'distance_abort', 'samples': samples,
                    'abort_time': t, 'abort_distance': dist}
        if strategy == 'left_when_stopped' and state[3] < .05 and dist < 1.5:
            seed = np.zeros((n, 2))
            seed[:, 1] = .8
            solver.seed_solver._initial_guess = lambda s, g: (project_controls(seed, s[3], cfg['base']), True)
        else:
            solver.seed_solver._initial_guess = initial_guess
        out = solver.solve(state, [1., 0.], previous,
                           [{'mean_states': np.array(means), 'cov_states': np.array(covs)}],
                           np.random.default_rng(sampling_seed+cycle), allow_negative_initial=True,
                           allow_above_limit_initial=True)
        # Synchronous ideal model: runtime is recorded but does not advance time.
        u = out.controls[0] if out.accepted else np.zeros(2)
        if not out.accepted:
            u = project_controls([[-1., 0.]], state[3], cfg['base'])[0]
        samples.append({'t': t, 'state': state.tolist(), 'distance': dist, 'accepted': out.accepted,
                        'status': out.status, 'reason': out.fallback_reason, 'control': u.tolist(),
                        'seconds': out.solve_seconds})
        state = step(state, u, dt)
        previous = u.copy()
        if np.linalg.norm(state[:2]-[1., 0.]) <= .1 and state[3] <= .05:
            return {'strategy': strategy, 'seed': sampling_seed, 'end': 'goal', 'samples': samples}
    return {'strategy': strategy, 'seed': sampling_seed, 'end': 'time_limit', 'samples': samples}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seeds', type=int, nargs='+', default=[20261032, 20261033, 20261034])
    args = parser.parse_args()
    trials = [simulate(strategy, seed) for strategy in ('baseline', 'left_when_stopped') for seed in args.seeds]
    payload = {'caveat': __doc__, 'trials': trials}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, allow_nan=False)+'\n')
    for trial in trials:
        rows = trial['samples']
        print(trial['strategy'], trial['seed'], trial['end'], len(rows),
              'min_distance', min(row['distance'] for row in rows),
              'failure', sum(not row['accepted'] for row in rows),
              'over_100ms', sum(row['seconds'] > .1 for row in rows))
