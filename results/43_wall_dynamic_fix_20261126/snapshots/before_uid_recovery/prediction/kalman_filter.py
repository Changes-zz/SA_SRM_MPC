"""Task §3: linear Gaussian CV filter with a Joseph covariance update."""
import numpy as np


def vector(value, size, name):
    result = np.array(value, dtype=float, copy=True)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"{name} must be a finite ({size},) vector")
    return result


def covariance(value, size, name, positive_definite=False):
    result = np.array(value, dtype=float, copy=True)
    if result.shape != (size, size) or not np.isfinite(result).all():
        raise ValueError(f"{name} must be a finite ({size}, {size}) matrix")
    tolerance = 1e-12 * max(1., float(np.max(np.abs(result))))
    if np.max(np.abs(result - result.T)) > tolerance:
        raise ValueError(f"{name} must be symmetric")
    result = (result + result.T) / 2
    minimum = np.linalg.eigvalsh(result)[0]
    if minimum < -tolerance or (positive_definite and minimum <= 0):
        raise ValueError(f"{name} must be {'positive definite' if positive_definite else 'positive semidefinite'}")
    return result


def transition_matrix(dt):
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError("dt must be positive and finite")
    return np.array([[1., 0., dt, 0.], [0., 1., 0., dt],
                     [0., 0., 1., 0.], [0., 0., 0., 1.]])


def measurement_matrix():
    return np.array([[1., 0., 0., 0.], [0., 1., 0., 0.]])


def acceleration_process_covariance(dt, acceleration_std):
    """Q = sigma_a² G Gᵀ; per-step constant random acceleration, not a PSD density.

    G = [0.5 dt² I; dt I], state order [x,y,vx,vy]. Retains p-v correlation.
    This is an initial trial noise model, not an extra task-mandated formula.
    """
    transition_matrix(dt)
    if not np.isfinite(acceleration_std) or acceleration_std < 0:
        raise ValueError("acceleration_std must be nonnegative and finite")
    g = np.vstack([.5 * dt ** 2 * np.eye(2), dt * np.eye(2)])
    return acceleration_std ** 2 * g @ g.T


class KalmanFilter:
    def __init__(self, initial_mean, initial_covariance, process_covariance,
                 measurement_covariance, dt=.1):
        self.A = transition_matrix(dt)
        self.H = measurement_matrix()
        self.Q = covariance(process_covariance, 4, "Q")
        self.R = covariance(measurement_covariance, 2, "R", positive_definite=True)
        self._mean = vector(initial_mean, 4, "initial_mean")
        self._cov = covariance(initial_covariance, 4, "initial_covariance")
        self.gain = np.zeros((4, 2))
        self.innovation = np.zeros(2)
        self.innovation_covariance = self.R.copy()

    @property
    def mean(self):
        return self._mean.copy()

    @property
    def cov(self):
        return self._cov.copy()

    def predict(self):
        self._mean = self.A @ self._mean
        predicted = self.A @ self._cov @ self.A.T + self.Q
        self._cov = (predicted + predicted.T) / 2
        return self.mean, self.cov

    def update(self, measurement):
        measurement = vector(measurement, 2, "measurement (position only)")
        innovation = measurement - self.H @ self._mean
        s = self.H @ self._cov @ self.H.T + self.R
        # Solve S Kᵀ = (P Hᵀ)ᵀ; never form a matrix inverse.
        gain = np.linalg.solve(s, (self._cov @ self.H.T).T).T
        mean = self._mean + gain @ innovation
        residual = np.eye(4) - gain @ self.H
        joseph = residual @ self._cov @ residual.T + gain @ self.R @ gain.T
        self._mean, self._cov = mean, (joseph + joseph.T) / 2
        self.gain, self.innovation, self.innovation_covariance = gain, innovation, s
        return self.mean, self.cov
