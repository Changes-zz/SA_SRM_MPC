from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest

from settings import Config
from mpc.mpc_solver import MPCSolver
from mpc.robot_dynamics import step


def test_solve_improves_cost_and_warm_start_is_shifted():
    cfg = Config.load()
    solver = MPCSolver(cfg)
    first = solver.solve([0, 0, 0, 0], [3, 1], [0, 0])
    assert first.accepted and not first.warm_started
    assert first.objective <= first.seed_objective + 1e-6
    np.testing.assert_allclose(first.predicted_states[1], step([0, 0, 0, 0], first.controls[0], .1))
    state = first.predicted_states[1]
    guess, warm = solver._initial_guess(state, np.array([3, 1]))
    assert warm
    np.testing.assert_allclose(guess[:-1], first.controls[1:], atol=1e-8)
    second = solver.solve(state, [3, 1], first.controls[0])
    assert second.accepted and second.warm_started
    assert second.constraint_violation < 1e-12


def test_opposite_heading_seed_is_nonzero_and_feasible():
    solver = MPCSolver(Config.load())
    seed, warm = solver._initial_guess(np.array([0., 0., np.pi, 0.]), np.array([3., 0.]))
    assert not warm and np.any(np.abs(seed[:, 1]) > 0)
    assert solver.solve([0, 0, np.pi, 0], [3, 0], [0, 0]).accepted


@pytest.mark.parametrize("failure", ["status", "infeasible", "nan", "exception"])
def test_failed_or_invalid_solution_brakes_and_clears_warm_start(failure):
    cfg = Config.load()
    solver = MPCSolver(cfg)
    solver._last_controls = np.zeros((20, 2))
    fake = SimpleNamespace(x=np.zeros(40), success=True, status=0, message="fixture", nit=1, fun=1.)
    if failure == "status":
        fake.success = False
        fake.status = 9
    elif failure == "infeasible":
        fake.x[:] = 8
    elif failure == "nan":
        fake.fun = float("nan")
    kwargs = {"side_effect": RuntimeError("fixture failure")} if failure == "exception" else {"return_value": fake}
    with patch("mpc.mpc_solver.minimize", **kwargs):
        result = solver.solve([0, 0, 0, .5], [3, 0], [0, 0])
    assert not result.accepted
    assert solver._last_controls is None
    np.testing.assert_allclose(result.controls[0], [-1, 0])
    assert result.predicted_states[-1, 3] == 0
    assert result.constraint_violation < 1e-12


def test_invalid_initial_speed_rejected():
    with pytest.raises(ValueError):
        MPCSolver(Config.load()).solve([0, 0, 0, 2], [3, 0], [0, 0])


def test_stalled_warm_plan_retries_geometric_seed():
    solver = MPCSolver(Config.load())
    solver._last_controls = np.zeros((20, 2))
    guess, warm = solver._initial_guess(np.array([.17, 0., 0., 0.]), np.array([0., 0.]))
    assert not warm and solver._cold_restart
    assert np.any(np.abs(guess[:, 1]) > 0)
