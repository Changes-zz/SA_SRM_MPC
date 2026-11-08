from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest
from integration.settings import load_config
from integration.solver import IntegratedSolver
from tests.test_integration_math import setup_problem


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
