import numpy as np
import pytest
from risk.adaptive_theta import compute_prediction_uncertainty, adaptive_theta


def test_task_example_uncertainty_and_theta():
    sigma = compute_prediction_uncertainty([[[.04, 0], [0, .01]]])
    np.testing.assert_allclose(sigma, [.2])
    np.testing.assert_allclose(adaptive_theta(sigma), [2.])
    np.testing.assert_allclose(adaptive_theta([0, .1, .5, 2]), [0, 1, 5, 5])


def test_rotated_covariance_and_multiple_obstacle_batch():
    rotation = np.array([[1, -1], [1, 1]])/np.sqrt(2)
    covariance = rotation @ np.diag([.04, .01]) @ rotation.T
    batch = np.tile(covariance, (2, 20, 1, 1))
    sigma = compute_prediction_uncertainty(batch)
    assert sigma.shape == (2, 20)
    np.testing.assert_allclose(sigma, .2)


def test_roundoff_symmetry_and_tiny_negative_eigenvalues():
    sigma = compute_prediction_uncertainty([[[-1e-14, 1e-14], [0, 0]]])
    assert np.isfinite(sigma).all()
    assert sigma[0] < 1e-6
    np.testing.assert_array_equal(compute_prediction_uncertainty(np.zeros((20, 2, 2))), np.zeros(20))


def test_custom_theta_range_only_uses_sigma():
    np.testing.assert_allclose(adaptive_theta([0, .25, 1], theta_min=1, theta_max=3, sigma_ref=.5), [1, 2, 3])


@pytest.mark.parametrize("covariance", [[[[1, 0], [0, -1]]], [[[1, 1], [0, 1]]], np.zeros((2, 2)), [[[np.nan, 0], [0, 1]]]])
def test_invalid_covariances(covariance):
    with pytest.raises(ValueError):
        compute_prediction_uncertainty(covariance)


@pytest.mark.parametrize("kwargs", [dict(sigma=[-.1]), dict(sigma=[np.inf]), dict(sigma=[0], theta_min=-1),
    dict(sigma=[0], theta_max=0), dict(sigma=[0], sigma_ref=0)])
def test_invalid_theta_parameters(kwargs):
    with pytest.raises(ValueError):
        adaptive_theta(**kwargs)
