import numpy as np
import pytest

from risk.monte_carlo import prepare_risk_context


def test_fixed_theta_uses_same_samples_and_covariance_as_adaptive():
    pred = {'mean_states': np.zeros((3, 4)),
            'cov_states': np.stack([np.eye(4)*v for v in (.01, .04, .09)])}
    adaptive = prepare_risk_context([pred], 32, np.random.default_rng(42))
    fixed = prepare_risk_context([pred], 32, np.random.default_rng(42), fixed_theta=2.)
    uniform = prepare_risk_context([pred], 32, np.random.default_rng(42), fixed_theta=0.)
    np.testing.assert_array_equal(adaptive.samples, fixed.samples)
    np.testing.assert_array_equal(adaptive.sigma, fixed.sigma)
    np.testing.assert_array_equal(fixed.theta, 2.)
    np.testing.assert_allclose(uniform.weights, 1/32)
    assert np.ptp(adaptive.theta) > 0


@pytest.mark.parametrize('theta', [-1, float('nan'), float('inf')])
def test_bad_fixed_theta_is_rejected(theta):
    pred = {'mean_states': np.zeros((1, 4)), 'cov_states': np.eye(4)[None]}
    with pytest.raises(ValueError):
        prepare_risk_context([pred], 2, np.random.default_rng(1), fixed_theta=theta)
