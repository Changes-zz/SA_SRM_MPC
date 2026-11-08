import numpy as np
import pytest
from prediction.obstacle_predictor import ObstaclePredictor
from prediction.kalman_filter import acceleration_process_covariance


def predictor(q_std=.05):
    return ObstaclePredictor([0, 0, 0, 0], np.diag([4, 4, 1, 1]),
                             acceleration_process_covariance(.1, q_std), np.eye(2) * .15**2)


def test_time_alignment_first_correction_then_one_prediction_per_update():
    p = predictor()
    mean, cov = p.update([1, 2])
    np.testing.assert_allclose(mean, [4/4.0225, 8/4.0225, 0, 0])
    prior = p.filter.A @ mean
    prior_cov = p.filter.A @ cov @ p.filter.A.T + p.filter.Q
    measurement = np.array([1.1, 2.2])
    gain = np.linalg.solve(p.filter.H @ prior_cov @ p.filter.H.T + p.filter.R,
                           (prior_cov @ p.filter.H.T).T).T
    actual_mean, _ = p.update(measurement)
    np.testing.assert_allclose(actual_mean, prior + gain @ (measurement - p.filter.H @ prior))
    assert p.observation_count == 2


def test_horizon_shapes_cv_means_and_closed_form_covariance():
    p = predictor()
    p.update([1, 2])
    p.update([1.1, 2.05])
    means, covariance = p.filter.mean, p.filter.cov
    prediction = p.predict_horizon()
    expected_shapes = {"mean_states": (20, 4), "cov_states": (20, 4, 4),
                       "mean_positions": (20, 2), "mean_velocities": (20, 2), "cov_positions": (20, 2, 2)}
    assert {k: v.shape for k, v in prediction.items()} == expected_shapes
    for tau in range(1, 21):
        a_power = np.linalg.matrix_power(p.filter.A, tau)
        noise = sum(np.linalg.matrix_power(p.filter.A, i) @ p.filter.Q @
                    np.linalg.matrix_power(p.filter.A, i).T for i in range(tau))
        expected_cov = a_power @ covariance @ a_power.T + noise
        np.testing.assert_allclose(prediction["cov_states"][tau-1], expected_cov, atol=1e-13)
        np.testing.assert_allclose(prediction["mean_states"][tau-1],
                                   [*(means[:2] + tau*.1*means[2:]), *means[2:]])
    np.testing.assert_array_equal(prediction["mean_positions"], prediction["mean_states"][:, :2])
    np.testing.assert_array_equal(prediction["mean_velocities"], prediction["mean_states"][:, 2:])
    np.testing.assert_array_equal(prediction["cov_positions"], prediction["cov_states"][:, :2, :2])
    assert np.any(np.abs(prediction["cov_states"][:, :2, 2:]) > 0)


def test_horizon_is_repeatable_nonmutating_and_does_not_alias():
    p = predictor()
    p.update([1, 2])
    before = p.filter.mean, p.filter.cov, p.observation_count
    a, b = p.predict_horizon(), p.predict_horizon()
    for key in a:
        np.testing.assert_array_equal(a[key], b[key])
    a["mean_states"][:] = 999
    a["cov_states"][:] = 999
    np.testing.assert_array_equal(p.filter.mean, before[0])
    np.testing.assert_array_equal(p.filter.cov, before[1])
    assert p.observation_count == before[2]
    assert not np.any(a["mean_positions"] == 999)
    assert p.predict_horizon(1)["mean_states"].shape == (1, 4)


def test_default_forecast_covariance_grows_and_stays_psd():
    p = predictor()
    for k in range(50):
        p.update([.1*k, -.02*k])
    c = p.predict_horizon()["cov_states"]
    np.testing.assert_allclose(c, c.transpose(0, 2, 1), atol=1e-13)
    assert np.linalg.eigvalsh(c).min() >= -1e-12
    assert np.all(np.diff(np.linalg.eigvalsh(c[:, :2, :2])[:, -1]) >= -1e-12)


def test_negative_position_velocity_correlation_can_shrink_uncertainty():
    # Valid counterexample: monotonic growth is usual, not a general PSD theorem.
    cov = np.eye(4)
    cov[0, 2] = cov[2, 0] = -.8
    cov[1, 3] = cov[3, 1] = -.8
    p = ObstaclePredictor(np.zeros(4), cov, np.zeros((4, 4)), np.eye(2)*1e6)
    p.update([0, 0])
    prediction = p.predict_horizon()
    assert prediction["cov_positions"][0, 0, 0] < p.filter.cov[0, 0]
    assert np.linalg.eigvalsh(prediction["cov_states"]).min() >= -1e-12


def test_invalid_measurement_does_not_advance_time_or_state():
    p = predictor()
    p.update([1, 2])
    mean, cov, count = p.filter.mean, p.filter.cov, p.observation_count
    with pytest.raises(ValueError):
        p.update([1, 2, .3, .4])  # truth velocity must not enter observation
    np.testing.assert_array_equal(p.filter.mean, mean)
    np.testing.assert_array_equal(p.filter.cov, cov)
    assert p.observation_count == count


@pytest.mark.parametrize("horizon", [0, -1, 1.5, True])
def test_invalid_horizon(horizon):
    p = predictor()
    p.update([0, 0])
    with pytest.raises(ValueError):
        p.predict_horizon(horizon)


def test_observation_required_before_horizon():
    with pytest.raises(RuntimeError):
        predictor().predict_horizon()
