"""Position-only observations in, full joint Gaussian future states out."""
import numpy as np
from .kalman_filter import KalmanFilter, vector


class ObstaclePredictor:
    def __init__(self, initial_mean, initial_covariance, process_covariance,
                 measurement_covariance, dt=.1, horizon=20):
        self._check_horizon(horizon)
        self.horizon = horizon
        self.filter = KalmanFilter(initial_mean, initial_covariance,
                                   process_covariance, measurement_covariance, dt)
        self.observation_count = 0

    @staticmethod
    def _check_horizon(horizon):
        if isinstance(horizon, bool) or not isinstance(horizon, (int, np.integer)) or horizon < 1:
            raise ValueError("horizon must be a positive integer")

    def update(self, measurement):
        """First observation corrects the t=0 prior; later calls advance one dt.

        Every call represents the next equally spaced position observation.
        Validate before prediction so invalid measurements cannot advance time.
        """
        measurement = vector(measurement, 2, "measurement (position only)")
        if self.observation_count:
            self.filter.predict()
        result = self.filter.update(measurement)
        self.observation_count += 1
        return result

    def predict_horizon(self, horizon=None):
        """Predict tau=1..N from the current posterior, without mutating it."""
        n = self.horizon if horizon is None else horizon
        self._check_horizon(n)
        if self.observation_count == 0:
            raise RuntimeError("update with a position observation before predicting a horizon")
        mean, cov = self.filter.mean, self.filter.cov
        means, covariances = np.empty((n, 4)), np.empty((n, 4, 4))
        for k in range(n):
            mean = self.filter.A @ mean
            cov = self.filter.A @ cov @ self.filter.A.T + self.filter.Q
            cov = (cov + cov.T) / 2
            means[k], covariances[k] = mean, cov
        return {"mean_states": means, "cov_states": covariances,
                "mean_positions": means[:, :2].copy(),
                "mean_velocities": means[:, 2:].copy(),
                "cov_positions": covariances[:, :2, :2].copy()}
