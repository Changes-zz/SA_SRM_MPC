"""Timestamp adapter around the existing Stage 2 position-only predictor."""
import math
import numpy as np
from prediction.kalman_filter import transition_matrix, acceleration_process_covariance
from prediction.obstacle_predictor import ObstaclePredictor


class ObstacleTracking:
    def __init__(self, dt=.1, horizon=20, measurement_std=.15, acceleration_std=.05, max_gap=2.):
        if not all(math.isfinite(v) and v > 0 for v in (dt, measurement_std, max_gap)) or not math.isfinite(acceleration_std) or acceleration_std < 0:
            raise ValueError('invalid tracker parameters')
        self.dt, self.acceleration_std, self.max_gap = dt, acceleration_std, max_gap
        self.measurement_std, self.horizon = measurement_std, horizon
        self.reset()

    def reset(self):
        self.predictor = ObstaclePredictor([0., 0., 0., 0.], np.diag([4., 4., 1., 1.]),
            acceleration_process_covariance(self.dt, self.acceleration_std), np.eye(2)*self.measurement_std**2, self.dt, self.horizon)
        self.stamp = None
        self.last_observation = None

    def step(self, stamp, observation):
        if not math.isfinite(stamp) or stamp <= 0 or (self.stamp is not None and stamp <= self.stamp):
            return None
        if observation is not None:
            observation = np.asarray(observation, dtype=float)
            if observation.shape != (2,) or not np.isfinite(observation).all():
                raise ValueError('observation must be a finite position')
        if self.stamp is None:
            if observation is None:
                return None
            self.predictor.update(observation)
        else:
            elapsed = stamp - self.stamp
            if elapsed > self.max_gap or stamp - self.last_observation > self.max_gap:
                self.reset()
                return self.step(stamp, observation)
            f = self.predictor.filter
            f.A = transition_matrix(elapsed)
            f.Q = acceleration_process_covariance(elapsed, self.acceleration_std)
            f.predict()
            if observation is not None:
                f.update(observation)
                self.predictor.observation_count += 1
        self.stamp = stamp
        if observation is not None:
            self.last_observation = stamp
        f = self.predictor.filter
        f.A = transition_matrix(self.dt)
        f.Q = acceleration_process_covariance(self.dt, self.acceleration_std)
        return f.mean, f.cov, self.predictor.predict_horizon()


def prediction_validity(stamp, last_observation, has_estimate, max_observation_age, output_lifetime):
    """Validity is in the same ROS clock domain; transport receipt needs its own watchdog."""
    if not has_estimate or last_observation is None:
        return False, 'uninitialized', stamp
    age = stamp-last_observation
    if not math.isfinite(age) or age < 0 or age >= max_observation_age:
        return False, 'stale', stamp
    return True, 'observed' if age < 1e-9 else 'coasting', min(last_observation+max_observation_age, stamp+output_lifetime)
