#!/usr/bin/env python3
"""Compare explicit vs condensed static QP dimensions and measured work."""
import argparse
import json
from pathlib import Path
import sys
from time import perf_counter
import numpy as np
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.evaluation import CycleProblem
from integration.settings import load_config
from mpc.constraints import input_bounds, velocity_constraint


def benchmark(repeats):
    cfg = load_config()
    n = cfg['base'].model['horizon']
    rows = []
    for count in (0, 3, 9, 20, 100):
        angles = np.linspace(0., 2*np.pi, count, endpoint=False)
        circles = np.column_stack((1.5*np.cos(angles), 1.5*np.sin(angles), np.full(count, .15)))
        for condensed in (False, True):
            if not condensed and count > 20:
                continue  # avoid a 2,040-dimensional dense benchmark QP
            p = CycleProblem([0., 0., .1, .2], [1., .2], [0., 0.], None, cfg,
                             circles, condense_static=condensed)
            if condensed:
                upper = np.full((count, n), np.inf)
                upper[:, :3] = .004
                p.configure_static_floor(upper, .02)
            x = p.pack(np.zeros((n, 2)), np.empty((0, n)), np.zeros((count, n)))
            # Distinct vectors force fresh objective/analytic Jacobian work.
            evaluate_times = []
            for i in range(repeats):
                y = x.copy(); y[0] += 1e-6*i
                t = perf_counter(); value = p.evaluate(y); evaluate_times.append(perf_counter()-t)
            solve_times, iterations = [], []
            ib = input_bounds(cfg['base'])
            bounds = list(zip(ib.lb, ib.ub)) + [(0., None)]*p.nstatic_variables
            for _ in range(min(5, repeats)):
                velocity = velocity_constraint(p.state, cfg['base'])
                from scipy.optimize import LinearConstraint
                linear = LinearConstraint(np.column_stack((velocity.A, np.zeros((n, p.nstatic_variables)))),
                                          velocity.lb, velocity.ub)
                constraints = [linear]
                if count:
                    constraints.append({'type': 'ineq', 'fun': lambda z: p.evaluate(z)['constraint'],
                                        'jac': lambda z: p.evaluate(z)['constraint_jac']})
                t = perf_counter()
                r = minimize(lambda z: p.evaluate(z)['objective'], x, method='SLSQP',
                             jac=lambda z: p.evaluate(z)['gradient'], bounds=bounds,
                             constraints=constraints, options={'maxiter': 5, 'ftol': 1e-6})
                solve_times.append(perf_counter()-t); iterations.append(r.nit)
            rows.append(dict(circles=count, formulation='condensed' if condensed else 'explicit',
                             decision_variables=len(x), static_variables=p.nstatic_variables,
                             static_constraints=len(value['constraint']),
                             evaluation_median_ms=float(np.median(evaluate_times)*1e3),
                             slsqp_ms_per_iteration=float(sum(solve_times)/max(1,sum(iterations))*1e3)))
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--repeats', type=int, default=30)
    args = parser.parse_args()
    if args.repeats < 1: parser.error('repeats must be positive')
    rows = benchmark(args.repeats)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(rows, indent=2)+'\n')
    print(json.dumps(rows, indent=2))
