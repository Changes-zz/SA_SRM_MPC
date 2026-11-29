"""Exact slack elimination, conservative full-scene KS and safe timeout seeds."""
from unittest.mock import patch
import numpy as np
import pytest
from scipy.optimize._numdiff import approx_derivative
from integration.evaluation import CycleProblem, conservative_softmin
from integration.settings import load_config
from integration.solver import IntegratedSolver, StaticSolveBudgetExceeded
from tests.test_integration_math import setup_problem


@pytest.mark.parametrize('count', [0, 1, 4, 20, 100])
def test_all_static_circles_participate_without_additional_variables(count):
    cfg = load_config()
    angles = np.linspace(0., 2*np.pi, count, endpoint=False)
    circles = np.column_stack((np.cos(angles), np.sin(angles), np.full(count, .2)))
    problem = CycleProblem([0., 0., .1, .2], [2., 0.], [0., 0.], None, cfg,
                           circles, condense_static=True)
    problem.configure_static_floor(np.full((count, problem.n), np.inf), .02)
    value = problem.evaluate(np.zeros(2*problem.n))
    assert problem.nstatic == count and problem.nstatic_variables == 0
    assert value['gradient'].shape == (2*problem.n,)
    assert value['constraint'].shape == ((problem.n,) if count else (0,))
    assert value['static_slack'].shape == (count, problem.n)


def test_eliminated_objective_is_exact_explicit_slack_minimum_and_gradient_matches():
    cfg, context, _, x = setup_problem()
    circles = [[.8, .35, .2], [.3, -.4, .15], [3., 2., .3], [1.1, .6, .2]]
    explicit = CycleProblem([0., 0., .1, .4], [4., 1.], [.1, .05], context, cfg, circles)
    reduced = CycleProblem(explicit.state, explicit.goal, explicit.previous, context, cfg,
                           circles, condense_static=True)
    reduced.configure_static_floor(np.full((len(circles), reduced.n), np.inf), .02)
    value = reduced.evaluate(x)
    reference = explicit.evaluate(explicit.pack(value['controls'], value['slack'], value['static_slack']))
    assert value['objective'] == pytest.approx(reference['objective'], abs=1e-12)
    np.testing.assert_array_equal(value['risks'], reference['risks'])
    np.testing.assert_allclose(value['gradient'], approx_derivative(
        lambda z: reduced.evaluate(z)['objective'], x, method='3-point').ravel(), atol=2e-5, rtol=2e-6)
    np.testing.assert_allclose(value['constraint_jac'], approx_derivative(
        lambda z: reduced.evaluate(z)['constraint'], x, method='3-point'), atol=2e-7, rtol=1e-5)
    # A fourth circle changes both the objective and the hard constraint:
    # there is no hidden nearest-three truncation.
    changed = CycleProblem(explicit.state, explicit.goal, explicit.previous, context, cfg,
        [*circles[:3], [.5, .05, .3]], condense_static=True)
    changed.configure_static_floor(np.full((4, reduced.n), np.inf), .02)
    other = changed.evaluate(x)
    assert other['objective'] > value['objective']
    assert np.any(other['constraint'] < value['constraint']-.05)


def test_ks_lower_bound_error_stability_and_permutation_invariance():
    rng = np.random.default_rng(1)
    gaps = rng.uniform(-1e6, 1e6, (100, 20))
    gaps[:2, :4] = .03  # equal, simultaneously active walls
    jac = rng.normal(size=(100, 20, 40))
    result, gradient = conservative_softmin(gaps, jac)
    assert np.isfinite(result).all() and np.isfinite(gradient).all()
    assert np.all(result <= gaps.min(axis=0)+1e-10)
    assert np.all(result >= gaps.min(axis=0)-.001-1e-10)
    shuffled, shuffled_grad = conservative_softmin(gaps[::-1], jac[::-1])
    np.testing.assert_allclose(result, shuffled)
    np.testing.assert_allclose(gradient, shuffled_grad)
    # Unnormalised aggregation cannot certify a negative individual gap.
    gaps[99, 5] = -1e7
    assert conservative_softmin(gaps, jac)[0][5] < 0.


@pytest.mark.parametrize('dynamic', [False, True])
def test_timeout_before_first_callback_has_guarded_full_scene_candidate(dynamic):
    cfg = load_config()
    n = cfg['model']['horizon']
    pred = {'mean_states': np.tile([4., 0., -.1, 0.], (n, 1)),
            'cov_states': np.tile(np.eye(4)[None]*.001, (n, 1, 1))}
    solver = IntegratedSolver(cfg)
    with patch('integration.solver.minimize', side_effect=StaticSolveBudgetExceeded('before callback')):
        result = solver.solve([0., 0., 0., 0.], [2., 0.], [0., 0.], [pred] if dynamic else [],
            np.random.default_rng(3), static_obstacles=[[0., 1.2, .2], [0., -1.2, .2], [-1., 1., .2], [-1., -1., .2]],
            static_escape=True)
    assert result.accepted and result.fallback_reason == 'budget_candidate'
    assert not result.solver_success and result.status == 9
    assert result.violation <= cfg['solver']['constraint_tolerance']
    assert result.components['static_obstacle_count'] == 4
    assert result.components['static_decision_variables'] == 0
    assert result.components['static_constraint_count'] == n
    assert solver.context_preparations == int(dynamic)
    assert np.min(result.states[:, 3]) >= 0.


def test_fourth_circle_cannot_be_omitted_by_timeout_fallback():
    cfg = load_config()
    circles = [[0., 1.2, .2], [0., -1.2, .2], [-1., 0., .2], [.515, 0., .2]]
    with patch('integration.solver.minimize', side_effect=StaticSolveBudgetExceeded('before callback')):
        result = IntegratedSolver(cfg).solve([0., 0., np.pi, 0.], [-2., 0.], [0., 0.], [],
            np.random.default_rng(3), static_obstacles=circles, static_escape=True)
    assert not result.accepted and result.violation > 0.


def test_dense_corridor_with_one_hundred_circles_solves_with_full_scene_guards():
    cfg = load_config()
    cfg['base'].limits['speed'][1] = .28
    xs = np.linspace(-1., 2., 50)
    circles = np.column_stack((np.tile(xs, 2), np.repeat([-.65, .65], 50), np.full(100, .1)))
    result = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [1.5, 0.], [0., 0.], [],
        np.random.default_rng(2), static_obstacles=circles, static_escape=True)
    assert result.accepted and result.violation <= cfg['solver']['constraint_tolerance']
    assert result.states[-1, 0] > .3
    assert np.max(np.abs(result.states[:, 1])) < .01
    assert result.components['static_obstacle_count'] == 100
    assert result.components['static_decision_variables'] == 0
    assert result.components['static_constraint_count'] == cfg['model']['horizon']


def test_eliminated_upper_bounds_and_escape_non_worsening_are_in_distance_floor():
    cfg = load_config()
    problem = CycleProblem([0., 0., np.pi, 0.], [-1., 0.], [0., 0.], None, cfg,
                           [[.59, 0., .2], [0., 1., .2]], condense_static=True)
    upper = np.full((2, problem.n), np.inf)
    upper[:, :3] = .004
    upper[0, :3] = .018
    problem.configure_static_floor(upper, .02, no_worsening=True)
    assert np.all(problem.static_floor[0, :3] >= .59-.0018)
    assert np.all(problem.static_floor[:, 3:] == .52)
    assert np.all(problem.static_floor[1, :3] >= .601)
