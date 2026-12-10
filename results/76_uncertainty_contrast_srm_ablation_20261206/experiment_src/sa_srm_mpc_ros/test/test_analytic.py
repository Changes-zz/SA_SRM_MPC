from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest

from settings import Config
from mpc.analytic_solver import AnalyticMPCSolver, Stage1Evaluation
from mpc.constraints import velocity_constraint
from mpc.mpc_objective import objective
from mpc.robot_dynamics import rollout


def numerical_jac(fun, x, eps=1e-6):
    columns = []
    for i in range(len(x)):
        d = np.zeros_like(x); d[i] = eps
        columns.append((np.asarray(fun(x+d))-np.asarray(fun(x-d)))/(2*eps))
    return np.stack(columns, axis=-1)


@pytest.mark.parametrize('seed', range(12))
def test_gradient_and_linear_constraints_centered_differences(seed):
    rng = np.random.default_rng(seed)
    cfg = Config.load()
    state = np.array([rng.uniform(-3, 3), rng.uniform(-3, 3), rng.uniform(-4, 4),
                      (0., 1., rng.uniform(0, 1))[seed % 3]])
    goal = rng.uniform(-3, 3, 2)
    previous = rng.uniform(-.5, .5, 2)
    controls = rng.uniform(-1, 1, (20, 2))
    if seed % 2 == 0:
        controls[0] = [1 - 1e-8, -1.5 + 1e-8]
    flat = controls.ravel()
    p = Stage1Evaluation(state, goal, previous, cfg)
    value, grad, states = p.evaluate(flat)
    np.testing.assert_allclose(value, objective(flat, state, goal, previous, cfg), atol=1e-12, rtol=1e-12)
    np.testing.assert_allclose(states, rollout(state, controls, .1), atol=1e-12, rtol=1e-12)
    numeric = numerical_jac(lambda x: objective(x, state, goal, previous, cfg), flat)
    np.testing.assert_allclose(grad, numeric, atol=1e-6, rtol=1e-5)
    con = velocity_constraint(state, cfg)
    numeric_con = numerical_jac(lambda x: state[3]+con.A @ x, flat)
    np.testing.assert_allclose(con.A, numeric_con, atol=1e-6, rtol=1e-5)


def test_cache_owns_candidate_and_jacobian_and_refreshes():
    cfg = Config.load(); x = np.zeros(40)
    p = Stage1Evaluation([0,0,0,.3], [1,2], [0,0], cfg)
    v1 = p.fun(x); g = p.jac(x); g[:] = float('nan')
    assert np.isfinite(p.jac(x)).all()
    x[0] = .5
    assert p.fun(x) != v1
    assert np.isfinite(p.jac(x)).all()


@pytest.mark.parametrize('failure', ['status','infeasible','nan','exception'])
def test_candidate_failure_brakes_and_clears_warm_start(failure):
    solver = AnalyticMPCSolver(Config.load()); solver._last_controls=np.zeros((20,2))
    fake=SimpleNamespace(x=np.zeros(40),success=True,status=0,message='fixture',nit=1,nfev=1,njev=1,fun=1.)
    if failure=='status':fake.success=False
    if failure=='infeasible':fake.x[:]=8
    if failure=='nan':fake.fun=float('nan')
    kwargs={'side_effect':RuntimeError('fixture failure')} if failure=='exception' else {'return_value':fake}
    with patch('mpc.analytic_solver.minimize',**kwargs):
        result=solver.solve([0,0,0,.5],[3,0],[0,0])
    assert not result.accepted and solver._last_controls is None
    np.testing.assert_allclose(result.controls[0],[-1,0])
    assert result.constraint_violation < 1e-12
