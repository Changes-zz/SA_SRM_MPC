import numpy as np
import pytest
from scipy.integrate import quad
from risk.spectral_risk import spectral_function, spectral_weights, spectral_risk


@pytest.mark.parametrize("theta", [0., 1e-300, 1e-12, 1e-8, .5, 2., 5., 50., 1000.])
def test_weights_nonnegative_normalized_nondecreasing_and_finite(theta):
    weights = spectral_weights(theta, 64)
    assert np.isfinite(weights).all() and np.all(weights >= 0)
    assert abs(weights.sum()-1) < 1e-12
    assert np.all(np.diff(weights) >= -1e-14)


@pytest.mark.parametrize("theta", [0., 1e-8, .2, 2., 5.])
def test_weights_are_integrals_of_the_prescribed_spectral_function(theta):
    weights = spectral_weights(theta, 8)
    expected = [quad(lambda u: float(spectral_function(theta, u)), i/8, (i+1)/8)[0] for i in range(8)]
    np.testing.assert_allclose(weights, expected, atol=1e-13, rtol=1e-12)
    assert abs(quad(lambda u: float(spectral_function(theta, u)), 0, 1)[0]-1) < 1e-12


def test_task_four_losses_mean_and_theta_monotonicity():
    losses = [0, .1, .3, 1.]
    assert spectral_risk(losses, spectral_weights(0, 4)) == .35
    risks = [spectral_risk(losses, spectral_weights(theta, 4)) for theta in np.linspace(0, 5, 101)]
    assert np.all(np.diff(risks) >= -1e-14)
    assert risks[-1] > risks[0]


def test_constants_bounds_sorting_permutation_and_single_sample():
    rng = np.random.default_rng(2)
    losses = rng.uniform(0, 2, 64)
    for theta in (0, 1, 5):
        weights = spectral_weights(theta, 64)
        value = spectral_risk(losses, weights)
        assert losses.mean()-1e-13 <= value <= losses.max()+1e-13
        assert abs(spectral_risk(np.full(64, .4), weights)-.4) < 1e-13
        assert spectral_risk(losses, weights) == spectral_risk(losses[::-1], weights)
    assert spectral_risk([.7], spectral_weights(5, 1)) == .7


def test_spectral_function_limit_extremes_and_nondecreasing_quantiles():
    u = np.linspace(0, 1, 201)
    np.testing.assert_array_equal(spectral_function(0, u), np.ones_like(u))
    np.testing.assert_allclose(spectral_function(1e-12, u), 1, atol=1e-12)
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        values = spectral_function(1000, u)
        assert np.isfinite(values).all() and np.all(np.diff(values) >= 0)


@pytest.mark.parametrize("theta,count", [(-1, 64), (np.nan, 64), (0, 0), (1, 1.5), (1, True)])
def test_invalid_weights_arguments(theta, count):
    with pytest.raises(ValueError):
        spectral_weights(theta, count)


@pytest.mark.parametrize("losses,weights", [([], []), ([0, 1], [1]), ([0, np.inf], [.5, .5]),
    ([0, 1], [-.1, 1.1]), ([0, 1], [.1, .1])])
def test_invalid_risk_arguments(losses, weights):
    with pytest.raises(ValueError):
        spectral_risk(losses, weights)
