from copy import deepcopy
import json
import numpy as np
import pytest

from settings import Config
from environment.simulation import goal_reached, simulate, save_result
from mpc.robot_dynamics import rollout


@pytest.mark.parametrize("heading", [0, np.pi / 2, -np.pi / 2, np.pi])
def test_closed_loop_different_headings(heading):
    cfg = Config.load()
    result = simulate(cfg, [0, 0, heading, 0], [3, 0])
    assert result.summary["reached"]
    assert result.summary["solver_failures"] == 0
    assert result.summary["max_constraint_violation"] < 1e-12
    assert result.summary["final_distance"] <= cfg.simulation["position_tolerance"]
    assert result.summary["final_speed"] <= cfg.simulation["speed_tolerance"]
    # Exact entire executed trajectory must match applying one input per MPC cycle.
    np.testing.assert_allclose(result.states, rollout(result.states[0], result.controls, .1), atol=1e-12)
    for r, prediction in zip(result.records, result.predictions):
        assert r["accepted"]
        assert np.all(prediction[:, 3] >= -1e-12)
        assert np.all(prediction[:, 3] <= 1 + 1e-12)
    assert np.all(np.abs(result.controls[:, 0]) <= 1 + 1e-12)
    assert np.all(np.abs(result.controls[:, 1]) <= 1.5 + 1e-12)


def test_goal_requires_position_and_speed_inclusive():
    assert goal_reached([.1, 0, 9, .05], [0, 0], .1, .05)
    assert not goal_reached([0, 0, 0, .051], [0, 0], .1, .05)
    assert not goal_reached([.101, 0, 0, 0], [0, 0], .1, .05)


def test_already_at_rest_goal_no_solve_and_records_roundtrip(tmp_path):
    cfg = Config.load()
    result = simulate(cfg, [1, 2, 0, 0], [1, 2])
    assert result.summary["reached"] and result.summary["steps"] == 0
    assert result.controls.shape == (0, 2)
    save_result(result, cfg, tmp_path)
    loaded = np.load(tmp_path / "trajectory.npz")
    np.testing.assert_array_equal(loaded["states"], result.states)
    assert json.loads((tmp_path / "summary.json").read_text())["reached"]


def test_at_goal_but_moving_must_not_immediately_finish():
    cfg = Config.load()
    cfg.simulation["max_steps"] = 1
    result = simulate(cfg, [0, 0, 0, .5], [0, 0])
    assert result.summary["steps"] == 1
    assert not result.summary["reached"]
    assert result.summary["termination"] == "max_steps"


def test_repeatability_excluding_wall_clock():
    cfg = deepcopy(Config.load())
    cfg.simulation["max_steps"] = 3
    first, second = simulate(cfg), simulate(cfg)
    np.testing.assert_allclose(first.controls, second.controls, atol=1e-10)
    np.testing.assert_allclose(first.predictions, second.predictions, atol=1e-10)


def test_near_goal_moving_can_brake_turn_and_return_regression():
    result = simulate(Config.load(), [0, 0, 0, .5], [0, 0])
    assert result.summary["reached"]
    assert result.summary["solver_failures"] == 0
    assert result.summary["max_constraint_violation"] < 1e-12
