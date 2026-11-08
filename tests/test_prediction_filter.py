import numpy as np
import pytest
from prediction.kalman_filter import (KalmanFilter, transition_matrix,
                                      measurement_matrix, acceleration_process_covariance)
from environment.dynamic_obstacle import DynamicObstacle


def make_filter():
    return KalmanFilter([1, 2, .5, -.2], np.diag([2., 3., 4., 5.]),
                        np.diag([.01, .02, .03, .04]), np.diag([.5, .25]))


def test_prescribed_matrices_and_cv_ground_truth():
    np.testing.assert_array_equal(transition_matrix(.1),
                                 [[1, 0, .1, 0], [0, 1, 0, .1], [0, 0, 1, 0], [0, 0, 0, 1]])
    np.testing.assert_array_equal(measurement_matrix(), [[1, 0, 0, 0], [0, 1, 0, 0]])
    obstacle = DynamicObstacle([1, 2, .5, -.2])
    for _ in range(20):
        obstacle.advance()
    np.testing.assert_allclose(obstacle.state, [2, 1.6, .5, -.2])
    observation = obstacle.observe(np.random.default_rng(2), np.eye(2) * .01)
    assert observation.shape == (2,)  # no truth velocity on sensor interface


def test_prediction_hand_calculated_state_and_covariance():
    kf = make_filter()
    mean, cov = kf.predict()
    np.testing.assert_allclose(mean, [1.05, 1.98, .5, -.2])
    np.testing.assert_allclose(cov, [[2.05, 0, .4, 0], [0, 3.07, 0, .5],
                                   [.4, 0, 4.03, 0], [0, .5, 0, 5.04]])


def test_update_hand_calculated_gain_mean_joseph():
    kf = make_filter()
    mean, cov = kf.update([2, 1])  # correction only, no predict
    np.testing.assert_allclose(kf.gain, [[.8, 0], [0, 12/13], [0, 0], [0, 0]])
    np.testing.assert_allclose(mean, [1.8, 14/13, .5, -.2])
    np.testing.assert_allclose(cov, np.diag([.4, 3/13, 4, 5]))
    np.testing.assert_allclose(kf.innovation, [1, -1])
    np.testing.assert_allclose(kf.innovation_covariance, np.diag([2.5, 3.25]))


def test_correlated_covariance_update_and_velocity_inference():
    kf = make_filter()
    kf.predict()
    prior, p = kf.mean, kf.cov
    h, r = kf.H, kf.R
    s = h @ p @ h.T + r
    # Independent Gaussian conditioning identity (not Joseph implementation).
    expected = p - p @ h.T @ np.linalg.solve(s, h @ p)
    mean, cov = kf.update([2, 1])
    np.testing.assert_allclose(cov, expected, atol=1e-14)
    assert mean[2] > prior[2] and mean[3] < prior[3]
    assert cov[0, 2] != 0  # retain position/velocity joint correlation


def test_trial_q_matches_discrete_acceleration_covariance():
    q = acceleration_process_covariance(.1, .2)
    np.testing.assert_allclose(q, [[1e-6, 0, 2e-5, 0], [0, 1e-6, 0, 2e-5],
                                 [2e-5, 0, 4e-4, 0], [0, 2e-5, 0, 4e-4]])
    assert np.linalg.eigvalsh(q).min() >= -1e-18
    np.testing.assert_array_equal(acceleration_process_covariance(.1, 0), np.zeros((4, 4)))


def test_long_run_joseph_stays_symmetric_psd():
    kf = KalmanFilter(np.zeros(4), np.eye(4) * 1e3,
                      acceleration_process_covariance(.1, .05), np.eye(2) * 1e-8)
    rng = np.random.default_rng(42)
    for _ in range(1000):
        kf.predict()
        kf.update(rng.normal(size=2))
        np.testing.assert_allclose(kf.cov, kf.cov.T, atol=1e-13)
        assert np.linalg.eigvalsh(kf.cov).min() >= -1e-12


@pytest.mark.parametrize("bad", [np.zeros(4), [0, np.nan], [[0, 0]]])
def test_update_rejects_invalid_position_observation_without_mutation(bad):
    kf = make_filter()
    before = kf.mean, kf.cov
    with pytest.raises(ValueError):
        kf.update(bad)
    np.testing.assert_array_equal(kf.mean, before[0])
    np.testing.assert_array_equal(kf.cov, before[1])


@pytest.mark.parametrize("name,value", [("process_covariance", -np.eye(4)),
    ("measurement_covariance", np.zeros((2, 2))), ("initial_covariance", np.ones((3, 3))),
    ("process_covariance", np.eye(4) + np.triu(np.ones((4, 4)), 1)), ("dt", 0)])
def test_invalid_filter_parameters(name, value):
    kwargs = dict(initial_mean=np.zeros(4), initial_covariance=np.eye(4),
                  process_covariance=np.zeros((4, 4)), measurement_covariance=np.eye(2), dt=.1)
    kwargs[name] = value
    with pytest.raises(ValueError):
        KalmanFilter(**kwargs)
