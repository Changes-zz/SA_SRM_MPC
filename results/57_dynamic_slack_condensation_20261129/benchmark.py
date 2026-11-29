"""Measured SLSQP work with identical full dynamic geometry and cost."""
from pathlib import Path
import json
import sys
from time import perf_counter
import numpy as np
from scipy.optimize import minimize, Bounds, LinearConstraint

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from integration.evaluation import CycleProblem
from integration.settings import load_config
from integration.solver import IntegratedSolver
from mpc.constraints import input_bounds, velocity_constraint

cfg = load_config(); n = cfg['model']['horizon']; rows = []
for count in (0, 1, 2, 4, 6, 10):
    predictions = []
    for angle in np.linspace(0., 2*np.pi, count, endpoint=False):
        means = np.tile([1.2*np.cos(angle), 1.2*np.sin(angle), -.1, .02], (n, 1))
        predictions.append(dict(mean_states=means, cov_states=np.tile(np.eye(4)[None]*.002, (n, 1, 1))))
    context = IntegratedSolver(cfg).prepare_context(predictions, np.random.default_rng(3))
    for condensed in (False, True):
        p = CycleProblem([0., 0., .1, .2], [.8, .5], [0., 0.], context, cfg, condense_dynamic=condensed)
        upper = np.maximum(0., p.clearance-.5-.1)
        if condensed:
            p.configure_dynamic_floor(upper)
        u = np.zeros((n, 2)); slack = np.zeros((count, n)); x = p.pack(u, slack, np.empty(0))
        ib = input_bounds(cfg['base'])
        bounds = Bounds(np.r_[ib.lb, np.zeros(p.ndynamic_variables)],
                        np.r_[ib.ub, [] if condensed else upper.ravel()])
        velocity = velocity_constraint(p.state, cfg['base'])
        linear = LinearConstraint(np.column_stack((velocity.A, np.zeros((n, p.ndynamic_variables)))),
                                  velocity.lb, velocity.ub)
        constraints = [linear]
        if count:
            constraints.append(dict(type='ineq', fun=lambda z: p.evaluate(z)['constraint'],
                                    jac=lambda z: p.evaluate(z)['constraint_jac']))
        times = []; nit = []
        for _ in range(3):
            start = perf_counter()
            r = minimize(lambda z: p.evaluate(z)['objective'], x, jac=lambda z: p.evaluate(z)['gradient'],
                         method='SLSQP', bounds=bounds, constraints=constraints,
                         options=dict(maxiter=6, ftol=1e-6))
            times.append(perf_counter()-start); nit.append(r.nit)
        rows.append(dict(targets=count, formulation='condensed' if condensed else 'explicit',
                         variables=len(x), constraints=count*n,
                         milliseconds_per_iteration=1000*sum(times)/sum(nit)))
destination = Path(__file__).resolve().with_name('benchmark.json')
destination.write_text(json.dumps(rows, indent=2)+'\n')
print(json.dumps(rows, indent=2))
