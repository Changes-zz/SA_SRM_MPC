from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest
from integration.settings import load_config
from integration.solver import IntegratedSolver, escape_better_than_braking
from tests.test_integration_math import setup_problem


def test_escape_guard_requires_improvement_and_continuous_physical_gap_for_every_obstacle():
    n = 5
    context = SimpleNamespace(mean_states=np.zeros((1, n, 4)))
    context.mean_states[0, :, 0] = .7
    braking = np.zeros((n+1, 4))
    escape = braking.copy()
    escape[2:, 0] = [-.02, -.04, -.06, -.08]
    clearance = np.full((1, n), .8)
    assert escape_better_than_braking(escape, braking, context, clearance, .5, .02, .1)
    assert not escape_better_than_braking(braking, braking, context, clearance, .5, .02, .1)
    context.mean_states[0, :, 0] = .51
    assert not escape_better_than_braking(escape, braking, context, clearance, .5, .02, .1)
    context.mean_states = np.zeros((2, n, 4))
    context.mean_states[0, :, 0] = .7
    context.mean_states[1, :, 0] = -.7
    assert not escape_better_than_braking(escape, braking, context, np.full((2, n), .8), .5, .02, .1)


def test_online_budget_stops_dynamic_solve_and_preserves_previous_warm_seed():
    cfg = load_config()
    n = cfg['model']['horizon']
    pred = {'mean_states': np.tile([4., 0., 0., 0.], (n, 1)),
            'cov_states': np.tile(np.eye(4)[None, :, :] * .001, (n, 1, 1))}
    solver = IntegratedSolver(cfg)
    solver.seed_solver._last_controls = np.tile([0., .1], (n, 1))
    solver.last_slack = np.zeros((1, n))
    with patch('integration.solver.perf_counter', side_effect=[0., 1., 1.]):
        out = solver.solve([0., 0., 0., .2], [4., 0.], [0., 0.], [pred],
                           np.random.default_rng(2), online_budget=.1)
    assert not out.accepted and out.fallback_reason == 'dynamic_solve_budget'
    assert out.warm_started and solver.seed_solver._last_controls is not None


def test_multiple_dynamic_obstacles_use_relaxed_convergence_without_affecting_single():
    cfg, context, _, _ = setup_problem()
    prediction = {'mean_states': context.mean_states[0], 'cov_states': context.cov_states[0]}
    options = []
    def capture(*args, **kwargs):
        options.append(kwargs['options'])
        raise RuntimeError('capture options')
    with patch('integration.solver.minimize', side_effect=capture):
        for obstacles in ([prediction], [prediction, prediction]):
            IntegratedSolver(cfg).solve([0., 0., 0., .2], [4., 0.], [0., 0.],
                                        obstacles, np.random.default_rng(2))
    assert options[0]['ftol'] == cfg['solver']['ftol']
    assert options[1]['ftol'] == 1e-4 and options[1]['maxiter'] == 55


def test_solver_uses_fixed_risk_context_and_warm_start():
    cfg, context, _, _ = setup_problem()
    prediction = {"mean_states": context.mean_states[0], "cov_states": context.cov_states[0]}
    solver = IntegratedSolver(cfg)
    rng = np.random.default_rng(17)
    first = solver.solve([0, 0, 0, .2], [4, 0], [0, 0], [prediction], rng)
    assert first.accepted, first.message
    assert not first.warm_started and solver.context_preparations == 1
    second = solver.solve(first.states[1], [4, 0], first.controls[0], [prediction], rng)
    assert second.accepted and second.warm_started
    assert solver.context_preparations == 2
    assert first.violation < 1e-10 and second.violation < 1e-10
    assert first.components["risk_cost"] > 0
    assert not np.array_equal(first.context.samples, second.context.samples)


def test_risk_weight_can_change_control_decision_with_identical_samples():
    cfg, context, _, _ = setup_problem()
    p = {"mean_states": context.mean_states[0], "cov_states": context.cov_states[0]}
    low, high = deepcopy(cfg), deepcopy(cfg)
    low["risk"]["weight"], high["risk"]["weight"] = 0., 20.
    a = IntegratedSolver(low).solve([0, 0, 0, .2], [4, 0], [0, 0], [p], np.random.default_rng(17))
    b = IntegratedSolver(high).solve([0, 0, 0, .2], [4, 0], [0, 0], [p], np.random.default_rng(17))
    assert a.accepted and b.accepted
    np.testing.assert_array_equal(a.context.samples, b.context.samples)
    np.testing.assert_array_equal(a.context.weights, b.context.weights)
    assert np.max(np.abs(a.controls-b.controls)) > 1e-3


@pytest.mark.parametrize("failure", ["status", "nonfinite", "exception"])
def test_solver_failure_brakes_without_reusing_failed_warm_start(failure):
    cfg = load_config()
    solver = IntegratedSolver(cfg)
    n = cfg["model"]["horizon"]
    fake = SimpleNamespace(x=np.zeros(2*n), fun=0., success=False, status=9, message="fixture", nit=1)
    if failure == "nonfinite":
        fake.fun = np.nan
    kwargs = {"side_effect": RuntimeError("fixture")} if failure == "exception" else {"return_value": fake}
    with patch("integration.solver.minimize", **kwargs):
        result = solver.solve([0, 0, 0, .5], [4, 0], [.2, 0], [], np.random.default_rng(2))
    assert not result.accepted
    np.testing.assert_allclose(result.controls[0], [-1, 0])
    assert result.states[-1, 3] == 0
    assert solver.seed_solver._last_controls is None
    assert result.violation < 1e-12


def test_experimental_status8_keeps_convergence_status_and_requires_no_worse_feasible_candidate():
    cfg = load_config()
    cfg['solver']['accept_status8'] = True
    def status8(fun, x0, **kwargs):
        return SimpleNamespace(x=x0.copy(), fun=fun(x0), success=False, status=8,
                               message='line search', nit=1)
    with patch('integration.solver.minimize', side_effect=status8):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [], np.random.default_rng(2))
    assert out.accepted and not out.solver_success and out.status == 8
    def worse(fun, x0, **kwargs):
        x = x0.copy()
        x[1] = 1.5
        return SimpleNamespace(x=x, fun=fun(x), success=False, status=8, message='line search', nit=1)
    with patch('integration.solver.minimize', side_effect=worse):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [], np.random.default_rng(2))
    assert not out.accepted
    def infeasible(fun, x0, **kwargs):
        x = x0.copy()
        x[0] = 10.
        return SimpleNamespace(x=x, fun=fun(x), success=False, status=8, message='line search', nit=1)
    with patch('integration.solver.minimize', side_effect=infeasible):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [], np.random.default_rng(2))
    assert not out.accepted
    n = cfg['model']['horizon']
    near = {'mean_states': np.tile([.5, 0., 0., 0.], (n, 1)),
            'cov_states': np.repeat((np.eye(4)*.0001)[None], n, axis=0)}
    with patch('integration.solver.minimize', side_effect=status8):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [near], np.random.default_rng(2))
    assert not out.accepted and out.fallback_reason == 'first_step_mean_gap_guard'


def test_experimental_directional_seed_only_for_cold_near_obstacle():
    cfg = load_config()
    cfg['solver']['directional_seed'] = True
    n = cfg['model']['horizon']
    cov = np.repeat((np.eye(4)*.0001)[None], n, axis=0)
    def observed_seed(x):
        initial = []
        def fail(fun, x0, **kwargs):
            initial.append(x0.copy())
            raise RuntimeError('fixture')
        pred = {'mean_states': np.tile([x, 0., 0., 0.], (n, 1)), 'cov_states': cov}
        with patch('integration.solver.minimize', side_effect=fail):
            IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [pred], np.random.default_rng(2))
        return initial[0][:2*n].reshape(n, 2)
    assert np.allclose(observed_seed(.9)[:10, 1], .5)
    assert np.allclose(observed_seed(4.)[:, 1], 0.)
