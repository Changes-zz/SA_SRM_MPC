import numpy as np
import pytest
from mpc.robot_dynamics import step, rollout, velocity_vector
from mpc.mpc_objective import goal_cost, control_cost, objective
from settings import Config


def test_euler_uses_old_speed_and_heading():
    s = np.array([1., 2., np.pi / 2, 0.4])
    np.testing.assert_allclose(step(s, [0.8, 1.0], 0.1), [1., 2.04, np.pi / 2 + .1, .48])
    np.testing.assert_allclose(velocity_vector(s), [0., .4], atol=1e-15)


def test_acceleration_does_not_instantly_displace_and_no_clipping():
    np.testing.assert_allclose(step([0, 0, 0, 0], [1, 0], .1), [0, 0, 0, .1])
    assert step([0, 0, 4, 1], [1, 1], .1)[3] == 1.1
    assert step([0, 0, 4, 1], [1, 1], .1)[2] == 4.1


def test_rollout_constant_heading():
    result = rollout([0, 0, 0, .5], np.zeros((20, 2)), .1)
    assert result.shape == (21, 4)
    np.testing.assert_allclose(result[-1], [1, 0, 0, .5])


def test_goal_cost_indexing_no_terminal_cost():
    states = np.array([[100, 100, 0, 0], [1, 0, 0, 0], [2, 0, 0, 0]])
    assert goal_cost(states, [0, 0], 2) == 10


def test_control_cost_first_difference_uses_executed_control():
    # effort=2*1+3*4+2*9+3*16=80; change=5*1+7*1+5*4+7*4=60
    assert control_cost(np.array([[1., 2.], [3., 4.]]), [0., 1.], [2., 3.], [5., 7.]) == 140


def test_objective_is_only_specified_two_costs():
    cfg = Config.load()
    controls = np.zeros((20, 2))
    assert objective(controls.ravel(), [0, 0, 0, 0], [1, 2], [0, 0], cfg) == 100


@pytest.mark.parametrize("state,control,dt", [([0]*3, [0]*2, .1), ([0]*4, [np.nan, 0], .1), ([0]*4, [0]*2, 0)])
def test_invalid_dynamics_input(state, control, dt):
    with pytest.raises(ValueError):
        step(state, control, dt)
