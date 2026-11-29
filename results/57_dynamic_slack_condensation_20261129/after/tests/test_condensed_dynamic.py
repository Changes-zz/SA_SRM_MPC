"""Exact dynamic slack minimisation keeps every chance-margin upper bound."""
import numpy as np
import pytest
from scipy.optimize._numdiff import approx_derivative
from integration.evaluation import CycleProblem
from integration.settings import load_config
from integration.solver import IntegratedSolver


def problems(count, static=False):
    cfg = load_config(); n = cfg['model']['horizon']
    preds = []
    for i in range(count):
        means = np.tile([.7+.2*i, .12*(-1)**i, -.1, .03], (n, 1))
        means[:, 0] -= np.arange(n)*.01
        preds.append(dict(mean_states=means, cov_states=np.tile(np.eye(4)[None]*.002, (n, 1, 1))))
    context = IntegratedSolver(cfg).prepare_context(preds, np.random.default_rng(4))
    circles = [[.6, .3, .2], [2., -1., .3]] if static else []
    kwargs = dict(static_obstacles=circles, condense_static=static)
    explicit = CycleProblem([0., 0., .2, .25], [2., .7], [.1, .05], context, cfg, **kwargs)
    reduced = CycleProblem(explicit.state, explicit.goal, explicit.previous, context, cfg,
                           condense_dynamic=True, **kwargs)
    if static:
        for p in (explicit, reduced):
            p.configure_static_floor(np.full((2, n), np.inf), .02)
    upper = np.full((count, n), .18)
    reduced.configure_dynamic_floor(upper)
    u = np.column_stack((np.full(n, .03), np.linspace(.03, -.04, n)))
    return cfg, explicit, reduced, upper, u


@pytest.mark.parametrize('count', [0, 1, 4, 8])
def test_dynamic_variables_removed_without_discarding_any_constraint(count):
    _, explicit, reduced, upper, u = problems(count)
    value = reduced.evaluate(reduced.pack(u, np.empty(0), np.empty(0)))
    reference = explicit.evaluate(explicit.pack(u, value['slack'], np.empty(0)))
    assert reduced.ndynamic_variables == 0
    assert explicit.ndynamic_variables == count*reduced.n
    assert len(value['gradient']) == 2*reduced.n
    assert len(value['constraint']) == count*reduced.n
    assert value['objective'] == pytest.approx(reference['objective'], abs=1e-12)
    np.testing.assert_array_equal(value['risks'], reference['risks'])
    np.testing.assert_allclose(value['slack'], np.maximum(0., reduced.clearance-np.linalg.norm(
        value['states'][None, 1:, :2]-reduced.context.mean_states[..., :2], axis=-1)) if count else np.empty((0,reduced.n)))
    # Reduced feasibility exactly equals existence of a bounded explicit slack.
    if count:
        np.testing.assert_array_equal(value['constraint'].reshape(count,-1)>=0,
                                      value['slack']<=upper)


@pytest.mark.parametrize('static', [False, True])
def test_exact_chain_rule_for_condensed_dynamic_cost_and_all_constraints(static):
    _, explicit, reduced, _, u = problems(4, static)
    x = reduced.pack(u, np.empty(0), np.empty(0)); value = reduced.evaluate(x)
    reference = explicit.evaluate(explicit.pack(u, value['slack'], np.empty(0)))
    assert value['objective'] == pytest.approx(reference['objective'], abs=1e-12)
    np.testing.assert_allclose(value['gradient'], approx_derivative(
        lambda z: reduced.evaluate(z)['objective'], x, method='3-point').ravel(), atol=3e-5, rtol=3e-6)
    np.testing.assert_allclose(value['constraint_jac'], approx_derivative(
        lambda z: reduced.evaluate(z)['constraint'], x, method='3-point'), atol=3e-7, rtol=1e-5)


def test_squared_hinge_is_continuously_differentiable_at_zero_slack():
    _, _, reduced, _, u = problems(1)
    x = reduced.pack(u, np.empty(0), np.empty(0))
    value = reduced.evaluate(x)
    reduced.clearance = np.linalg.norm(value['states'][None,1:,:2]-reduced.context.mean_states[...,:2],axis=-1)
    reduced.configure_dynamic_floor(np.full_like(reduced.clearance, .1))
    value = reduced.evaluate(x)
    assert not np.any(value['slack'])
    np.testing.assert_allclose(value['gradient'], approx_derivative(
        lambda z: reduced.evaluate(z)['objective'], x, method='3-point', abs_step=1e-8).ravel(), atol=2e-5, rtol=3e-6)
