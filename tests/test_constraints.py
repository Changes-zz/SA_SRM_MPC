import numpy as np
import pytest
from settings import Config
from mpc.constraints import input_bounds, velocity_constraint, project_controls, constraint_violation
from mpc.robot_dynamics import rollout


def test_all_future_speed_constraints_match_rollout():
    cfg = Config.load()
    state = [0, 0, 1, .6]
    controls = np.random.default_rng(42).uniform(-1, 1, (20, 2))
    cons = velocity_constraint(state, cfg)
    np.testing.assert_allclose(cons.A @ controls.ravel() + .6, rollout(state, controls, .1)[1:, 3])
    bounds = input_bounds(cfg)
    np.testing.assert_allclose(bounds.lb[:4], [-1, -1.5, -1, -1.5])


@pytest.mark.parametrize("speed", [0., .5, 1.])
def test_projection_and_violation_detect_each_bound(speed):
    cfg = Config.load()
    bad = np.full((20, 2), 9.)
    assert constraint_violation(rollout([0, 0, 0, speed], bad, .1), bad, cfg) > 1
    good = project_controls(bad, speed, cfg)
    assert constraint_violation(rollout([0, 0, 0, speed], good, .1), good, cfg) < 1e-14
    good = project_controls(-bad, speed, cfg)
    assert constraint_violation(rollout([0, 0, 0, speed], good, .1), good, cfg) < 1e-14
