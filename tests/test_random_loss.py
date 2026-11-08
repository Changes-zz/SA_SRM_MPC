import numpy as np
import pytest
from risk.random_loss import random_loss, loss_components


PARAMS = dict(robot_radius=.3, obstacle_radius=.3, d_safe=.5, h=.2, kappa=1., v_ref=1.)


def test_hand_calculation_surface_gap_closing_speed_and_multiplication():
    result = loss_components([0, 0], [1, 0], [[1.1, 0]], [[0, 0]], **PARAMS)
    np.testing.assert_allclose(result["surface_gap"], [.5])
    np.testing.assert_allclose(result["closing_speed"], [1])
    np.testing.assert_allclose(result["proximity"], [.5])
    np.testing.assert_allclose(result["losses"], [.75])


def test_A_loss_decreases_with_distance_fixed_closing_speed():
    distance = np.linspace(.65, 5, 100)
    positions = np.column_stack([distance, np.zeros_like(distance)])
    losses = random_loss([0, 0], [1, 0], positions, np.zeros_like(positions), **PARAMS)
    assert np.all(np.diff(losses) < 0)


def test_B_loss_increases_with_closing_speed_fixed_distance():
    closing = np.linspace(0, 4, 100)
    positions = np.tile([1.1, 0], (len(closing), 1))
    velocities = np.column_stack([-closing, np.zeros_like(closing)])
    losses = random_loss([0, 0], [0, 0], positions, velocities, **PARAMS)
    assert np.all(np.diff(losses) > 0)


def test_C_receding_and_tangential_motion_equal_proximity():
    result = loss_components([0, 0], [-1, 0], [[1.1, 0], [0, 1.1]], [[0, 0], [0, 0]], **PARAMS)
    np.testing.assert_array_equal(result["closing_speed"], [0, 0])
    np.testing.assert_array_equal(result["losses"], result["proximity"])


def test_D_many_random_losses_are_bounded():
    rng = np.random.default_rng(42)
    losses = random_loss([0, 0], [1, -.3], rng.uniform(-10, 10, (20000, 2)),
                         rng.uniform(-3, 3, (20000, 2)), **PARAMS)
    assert np.isfinite(losses).all()
    assert np.all((losses >= 0) & (losses <= 2))


def test_coincident_positions_and_exponential_extremes_stay_finite():
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        result = loss_components([0, 0], [1, 0], [[0, 0], [1e6, 0]], [[-1, 0], [0, 0]], **PARAMS)
        assert result["closing_speed"][0] == 0
        assert np.isfinite(result["losses"]).all()
        assert result["losses"][1] == 0
        large = random_loss([0, 0], [1e200, 0], [[1.1, 0]], [[0, 0]], **PARAMS)
        np.testing.assert_allclose(large, [1.])


def test_zero_kappa_translation_and_rotation_invariance():
    zero = dict(PARAMS, kappa=0)
    result = loss_components([0, 0], [1, 0], [[1, 0]], [[0, 0]], **zero)
    np.testing.assert_array_equal(result["losses"], result["proximity"])
    a = random_loss([0, 0], [1, 0], [[1.1, 0]], [[0, 0]], **PARAMS)
    b = random_loss([3, -2], [0, 1], [[3, -.9]], [[0, 0]], **PARAMS)
    np.testing.assert_allclose(a, b)


@pytest.mark.parametrize("key,value", [("h", 0), ("v_ref", 0), ("kappa", -1), ("robot_radius", -1)])
def test_invalid_parameters(key, value):
    with pytest.raises(ValueError):
        random_loss([0, 0], [0, 0], [[1, 0]], [[0, 0]], **dict(PARAMS, **{key: value}))


def test_invalid_or_nonfinite_sample_shapes():
    with pytest.raises(ValueError):
        random_loss([0, 0], [0, 0], [[1, 0]], [[0, 0], [0, 0]], **PARAMS)
    with pytest.raises(ValueError):
        random_loss([0, 0], [np.nan, 0], [[1, 0]], [[0, 0]], **PARAMS)
