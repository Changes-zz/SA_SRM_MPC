#!/usr/bin/env python3
"""Reconstruct head-on inputs from archived truth, not the unavailable KF posterior.

The recorded theta recovers only the largest positional standard deviation;
isotropic covariance and truth-derived mean/velocity are explicit assumptions.
Results therefore diagnose representative problems, not exact historical solves.
"""
import argparse
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.optimize._numdiff import approx_derivative

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.settings import load_config
from integration.solver import IntegratedSolver
from integration.evaluation import CycleProblem
from mpc.robot_dynamics import step
from mpc.constraints import project_controls


def run(trace, distances, ids, seed_offset=0, obstacle_radius=.3):
    requests, results = {}, {}
    for line in trace.open():
        event = json.loads(line)
        if event.get('event') == 'request':
            requests[event['plan_id']] = event
        elif event.get('event') == 'result' and event['plan_id'] in ids:
            results[event['plan_id']] = event
    rows = list(csv.DictReader(distances.open()))
    times = np.array([float(r['obstacle_stamp']) for r in rows])
    xy = np.array([[float(r['obstacle_x']), float(r['obstacle_y'])] for r in rows])
    cfg = load_config(ROOT / 'integration_config.yaml')
    # Archived run used 0.3 m even if the current Gazebo configuration changes.
    cfg['loss']['obstacle_radius'] = obstacle_radius
    cfg['base'].limits['speed'] = [0., .12]
    dt, horizon = cfg['model']['dt'], cfg['model']['horizon']
    out = []
    for plan_id in ids:
        result, request = results[plan_id], requests[plan_id]
        state = np.array(result['predicted'][0])
        stamp = result['state_stamp']
        # These are truth-derived assumptions, NOT a reconstructed KF velocity.
        pos = np.array([np.interp(stamp, times, xy[:, i]) for i in range(2)])
        t = dt * np.arange(1, horizon + 1)
        means = np.column_stack((pos[0] - .08*t, np.full(horizon, pos[1]),
                                 np.full(horizon, -.08), np.zeros(horizon)))
        sigma = np.array(result['theta'][0]) * .1
        cov = np.zeros((horizon, 4, 4))
        cov[:, 0, 0] = cov[:, 1, 1] = sigma**2
        # Velocity covariance is not recorded. Chosen small and PSD.
        cov[:, 2, 2] = cov[:, 3, 3] = .0004
        predictions = [{'mean_states': means, 'cov_states': cov}]
        first = step(state, [0., 0.], dt)
        clearance = (cfg['loss']['robot_radius'] + obstacle_radius + cfg['safety']['d_min'] +
                     np.sqrt(-2*np.log(cfg['safety']['delta']))*sigma[0])
        first_distance = float(np.linalg.norm(first[:2]-means[0, :2]))
        entry = {'plan_id': plan_id, 'stamp': stamp, 'state': state.tolist(),
                 'assumed_obstacle_position': pos.tolist(), 'assumed_velocity': [-.08, 0.],
                 'first_distance': first_distance, 'first_clearance': clearance,
                 'first_slack_lower_bound': max(0., clearance-first_distance),
                 'first_guard_limit': cfg['safety']['first_step_slack_limit'], 'solves': []}
        for seed_name, yaw in [('cold', None), ('left', .8), ('right', -.8)]:
            solver = IntegratedSolver(cfg)
            if yaw is not None:
                initial = np.zeros((horizon, 2))
                initial[:, 1] = yaw
                # Force the experimental seed: the production stationary-plan
                # cold-restart deliberately discards _last_controls here.
                solver.seed_solver._initial_guess = lambda state_, goal_: (
                    project_controls(initial, state_[3], cfg['base']), True)
            seed = cfg['simulation']['sampling_seed'] + plan_id + seed_offset
            solved = solver.solve(state, request['goal'], request['previous'], predictions,
                                  np.random.default_rng(seed), allow_negative_initial=True,
                                  allow_above_limit_initial=True)
            entry['solves'].append({'initialization': seed_name, 'accepted': solved.accepted,
                'success': solved.solver_success, 'status': solved.status, 'message': solved.message,
                'fallback_reason': solved.fallback_reason, 'raw_violation': solved.raw_violation,
                'seconds': solved.solve_seconds, 'first_control': solved.controls[0].tolist(),
                'first_slack': float(solved.slack[0, 0]),
                'max_slack': float(np.max(solved.slack)),
                'objective': float(solved.components['objective']),
                'terminal_state': solved.states[-1].tolist(),
                'min_mean_distance': float(np.min(np.linalg.norm(solved.states[1:, :2] - means[:, :2], axis=1)))})
        # Check derivatives at a nondegenerate point using the exact sampled context.
        solver = IntegratedSolver(cfg)
        context = solver.prepare_context(predictions, np.random.default_rng(cfg['simulation']['sampling_seed'] + plan_id + seed_offset))
        problem = CycleProblem(state, np.array(request['goal']), np.array(request['previous']), context, cfg)
        z = np.r_[np.tile([0.01, .15], horizon), np.full(horizon, .08)]
        value = problem.evaluate(z)
        grad_num = approx_derivative(lambda x: problem.evaluate(x)['objective'], z, method='3-point').ravel()
        jac_num = approx_derivative(lambda x: problem.evaluate(x)['constraint'], z, method='3-point')
        entry['gradient_max_abs_error'] = float(np.max(np.abs(value['gradient']-grad_num)))
        entry['constraint_jac_max_abs_error'] = float(np.max(np.abs(value['constraint_jac']-jac_num)))
        out.append(entry)
    return out


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--experiment', type=Path, default=ROOT/'results/13_r3_closed_20261118/head_on_01/run/experiment')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--ids', type=int, nargs='+', default=[425, 430])
    p.add_argument('--seed-offset', type=int, default=0)
    p.add_argument('--obstacle-radius', type=float, default=.3)
    args = p.parse_args()
    payload = {'caveat': __doc__, 'seed_offset': args.seed_offset, 'obstacle_radius': args.obstacle_radius,
               'cases': run(args.experiment/'controller.jsonl',
                            args.experiment/'obstacle_distances.csv', args.ids, args.seed_offset, args.obstacle_radius)}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, indent=2, allow_nan=False)+'\n')
    print(json.dumps(payload, indent=2, allow_nan=False))
