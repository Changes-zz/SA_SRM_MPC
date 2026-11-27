"""Simulation ground truth; only observe() output is passed to the predictor."""
import numpy as np
from prediction.kalman_filter import vector, covariance, transition_matrix


class DynamicObstacle:
    def __init__(self, initial_state, dt=.1):
        self._state = vector(initial_state, 4, "true initial state")
        self._dt = float(dt)
        transition_matrix(dt)  # validation only

    @property
    def state(self):
        return self._state.copy()

    def advance(self):
        # Strictly constant velocity ground truth, including in Q sensitivity runs.
        self._state[:2] += self._state[2:] * self._dt
        return self.state

    def observe(self, rng, measurement_covariance):
        r = covariance(measurement_covariance, 2, "sensor R", positive_definite=True)
        return self._state[:2] + rng.multivariate_normal(np.zeros(2), r)
