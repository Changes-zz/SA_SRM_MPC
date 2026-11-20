#!/usr/bin/env python3
"""Controlled offline comparison; no ROS time, actuator, lease or recovery model."""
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
from prediction.kalman_filter import KalmanFilter, transition_matrix, acceleration_process_covariance


def trial(seed, speed, directional, status8, duration):
    cfg = load_config(ROOT/'integration_config.yaml')
    cfg['base'].limits['speed'] = [0., speed]
    cfg['solver']['directional_seed'] = directional
    cfg['solver']['accept_status8'] = status8
    dt, n = cfg['model']['dt'], cfg['model']['horizon']
    q = acceleration_process_covariance(dt, cfg['filter']['acceleration_std'])
    rng_obs = np.random.default_rng(seed)
    initial_obs = np.array([4., 0.]) + rng_obs.normal(0., .05, 2)
    kf = KalmanFilter([*initial_obs, 0., 0.], np.diag([.0025, .0025, 1., 1.]), q, np.eye(2)*.0025, dt)
    solver = IntegratedSolver(cfg)
    state, previous, rows = np.zeros(4), np.zeros(2), []
    a = transition_matrix(dt)
    outcome = 'time_limit'
    for cycle in range(round(duration/dt)):
        t = cycle*dt
        truth = np.array([4.-.08*t, 0.])
        if cycle:
            kf.predict()
            kf.update(truth+rng_obs.normal(0., .05, 2))
        mean, cov = kf.mean, kf.cov
        means, covs = [], []
        for _ in range(n):
            mean, cov = a@mean, a@cov@a.T+q
            means.append(mean.copy()); covs.append(cov.copy())
        dist = float(np.linalg.norm(state[:2]-truth))
        if dist <= .5:
            outcome = 'distance_abort'
            rows.append({'t': t, 'distance': dist, 'state': state.tolist(), 'abort': True})
            break
        out = solver.solve(state, [4., 0.], previous,
                           [{'mean_states': np.array(means), 'cov_states': np.array(covs)}],
                           np.random.default_rng(20261032+seed+cycle), allow_negative_initial=True)
        u = out.controls[0] if out.accepted else project_controls([[-1., 0.]], state[3], cfg['base'])[0]
        sigma = float(np.sqrt(np.linalg.eigvalsh(covs[0][:2, :2])[-1]))
        required = (cfg['loss']['robot_radius'] + cfg['loss']['obstacle_radius'] + cfg['safety']['d_min'] +
                    np.sqrt(-2*np.log(cfg['safety']['delta']))*sigma)
        rows.append({'t': t, 'distance': dist, 'state': state.tolist(), 'control': u.tolist(),
                     'accepted': out.accepted, 'solver_success': out.solver_success, 'status': out.status,
                     'reason': out.fallback_reason, 'seconds': out.solve_seconds, 'warm_started': out.warm_started,
                     'first_slack': float(out.slack[0, 0]), 'required_first_distance': float(required)})
        state, previous = step(state, u, dt), u.copy()
        if np.linalg.norm(state[:2]-[4., 0.]) <= .1 and state[3] <= .05:
            outcome = 'goal'; break
    return {'seed': seed, 'speed': speed, 'directional': directional, 'accept_status8': status8,
            'outcome': outcome, 'samples': rows}


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--seeds', type=int, nargs='+', default=[17, 42, 73])
    p.add_argument('--speed', type=float, default=.25)
    p.add_argument('--duration', type=float, default=40.)
    args = p.parse_args()
    trials = [trial(seed, args.speed, direct, status8, args.duration)
              for direct, status8 in ((False, False), (True, False), (True, True)) for seed in args.seeds]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({'caveat': __doc__, 'trials': trials}, indent=2, allow_nan=False)+'\n')
    for tr in trials:
        rows = [r for r in tr['samples'] if 'accepted' in r]
        print(tr['seed'], tr['directional'], tr['accept_status8'], tr['outcome'],
              'min', round(min(x['distance'] for x in tr['samples']), 3),
              'rejected', sum(not x['accepted'] for x in rows),
              'accepted_status8', sum(x['accepted'] and not x['solver_success'] for x in rows),
              'over_100ms', sum(x['seconds'] > .1 for x in rows), flush=True)
