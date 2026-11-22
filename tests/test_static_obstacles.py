"""Hard static constraints, including their control sensitivities."""
import numpy as np
import pytest
from types import SimpleNamespace

from integration.evaluation import CycleProblem, static_segment_clearance
from integration.settings import load_config
from integration.solver import IntegratedSolver, static_plan_violation


def test_static_constraint_jacobian_matches_finite_difference():
    cfg = load_config()
    n = cfg['base'].model['horizon']
    problem = CycleProblem([0., 0., .2, .3], [3., 1.], [0., 0.], None,
                           cfg, [[1.2, .7, .2], [-.5, 1., .3]])
    x = np.r_[np.tile([.02, .1], n), np.full(2*n, .01)]
    value = problem.evaluate(x)
    eps = 1e-6
    numerical = np.column_stack([(problem.evaluate(x + np.eye(len(x))[i]*eps)['constraint'] -
                                  problem.evaluate(x - np.eye(len(x))[i]*eps)['constraint'])/(2*eps)
                                 for i in range(len(x))])
    np.testing.assert_allclose(value['constraint_jac'], numerical, atol=1e-7)
    assert value['constraint'].shape == (2*n,)


def test_static_constraint_enforced_even_without_dynamic_obstacles():
    cfg = load_config()
    solver = IntegratedSolver(cfg)
    # Already inside the hard static exclusion region: the immutable first
    # Euler position cannot be repaired by a future control.
    result = solver.solve([0., 0., 0., 0.], [2., 0.], [0., 0.], [],
                          np.random.default_rng(1), static_obstacles=[[.2, 0., .2]])
    assert not result.accepted
    assert result.violation > 0


def test_static_obstacle_validation():
    cfg = load_config()
    with pytest.raises(ValueError):
        CycleProblem([0., 0., 0., 0.], [1., 0.], [0., 0.], None, cfg, [[0., 0., -1.]])


def test_static_constraint_checks_between_discrete_positions():
    cfg = load_config()
    cfg['loss']['robot_radius'] = .01
    cfg['safety']['d_min'] = 0.
    n = cfg['base'].model['horizon']
    problem = CycleProblem([0., 0., 0., 1.], [2., 0.], [0., 0.], None, cfg, [[.05, 0., .01]])
    value = problem.evaluate(np.zeros(3*n))
    assert value['states'][0, 0] == 0. and value['states'][1, 0] == .1
    assert value['constraint'][0] > 0
    clearance = static_segment_clearance(value['states'], problem.static_obstacles, .01, 0.)
    assert clearance[0, 0] == pytest.approx(-.02)


def test_solver_rejects_knot_safe_plan_crossing_static_between_steps(monkeypatch):
    cfg = load_config()
    cfg['loss']['robot_radius'] = .01
    cfg['safety']['d_min'] = 0.
    n = cfg['base'].model['horizon']
    candidate = np.zeros(3*n)
    monkeypatch.setattr('integration.solver.minimize',
                        lambda *a, **kw: SimpleNamespace(success=True, status=0, message='', nit=1,
                                                          x=candidate, fun=1.))
    solver = IntegratedSolver(cfg)
    result = solver.solve([0., 0., 0., 1.], [2., 0.], [0., 0.], [], np.random.default_rng(1),
                          static_obstacles=[[.05, 0., .01]])
    assert not result.accepted
    assert result.fallback_reason == 'static_segment_guard'


def test_static_budget_timeout_falls_back_without_accepting_plan():
    cfg = load_config()
    cfg['solver']['static_solve_budget'] = 1e-12
    solver = IntegratedSolver(cfg)
    result = solver.solve([0., 0., 0., .1], [2., 0.], [0., 0.], [], np.random.default_rng(1),
                          static_obstacles=[[1., 1., .2]])
    assert not result.accepted
    assert result.fallback_reason == 'static_solve_budget'
    assert result.controls[0, 0] < 0


def test_static_budget_reuses_old_seed_only_for_next_optimization():
    cfg = load_config()
    cfg['solver']['static_solve_budget'] = 1e-12
    solver = IntegratedSolver(cfg)
    n = cfg['base'].model['horizon']
    prior = np.tile([.2, .1], (n, 1))
    solver.seed_solver._last_controls = prior.copy()
    result = solver.solve([0., 0., 0., .1], [2., 0.], [0., 0.], [], np.random.default_rng(1),
                          static_obstacles=[[1., 1., .2]])
    assert result.warm_started and not result.accepted
    assert result.fallback_reason == 'static_solve_budget'
    assert result.controls[0, 0] < 0
    np.testing.assert_array_equal(solver.seed_solver._last_controls, prior)


def test_small_static_slack_residual_is_repaired_before_acceptance(monkeypatch):
    cfg = load_config()
    n = cfg['base'].model['horizon']
    depth = .3 + .2 + .1 + .005 - .603
    candidate = np.r_[np.zeros(2*n), np.full(n, depth - 2e-5)]
    monkeypatch.setattr('integration.solver.minimize',
                        lambda *a, **kw: SimpleNamespace(success=True, status=0, message='', nit=1,
                                                          x=candidate, fun=1.))
    result = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [],
                                        np.random.default_rng(1), static_obstacles=[[.603, 0., .2]])
    assert result.raw_violation == pytest.approx(2e-5)
    assert result.accepted
    assert np.min(result.components['static_slack']) >= depth - 1e-12
    assert result.violation <= cfg['solver']['constraint_tolerance']


def test_large_raw_constraint_violation_is_not_repaired(monkeypatch):
    cfg = load_config()
    n = cfg['base'].model['horizon']
    candidate = np.r_[np.zeros(2*n), np.zeros(n)]
    monkeypatch.setattr('integration.solver.minimize',
                        lambda *a, **kw: SimpleNamespace(success=True, status=0, message='', nit=1,
                                                          x=candidate, fun=1.))
    result = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [],
                                        np.random.default_rng(1), static_obstacles=[[.603, 0., .2]])
    assert not result.accepted
    assert result.raw_violation > 1e-4


def test_static_plan_near_and_far_clearance_are_checked_separately():
    # Each value is distance beyond the full 0.1 m margin.
    assert static_plan_violation([[.01, .02, .03, -.05]], .1, .02) == 0.
    assert static_plan_violation([[.01, -.001, .03, .1]], .1, .02) == pytest.approx(.001)
    assert static_plan_violation([[.01, .02, .03, -.09]], .1, .02) == pytest.approx(.01)
