"""Shared finite-input checks; tolerances only handle floating-point residuals."""
import numpy as np


def finite_array(value, name):
    result = np.asarray(value, dtype=float)
    if not np.isfinite(result).all():
        raise ValueError(f"{name} must be finite")
    return result


def scalar(value, name, positive=False):
    result = finite_array(value, name)
    if result.ndim != 0 or result < 0 or (positive and result <= 0):
        raise ValueError(f"{name} must be a {'positive' if positive else 'nonnegative'} scalar")
    return float(result)


def count(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)) or value < 1:
        raise ValueError(f"{name} must be a positive integer")
    return int(value)


def covariance_stack(value, dimension, name):
    result = finite_array(value, name)
    if result.ndim < 3 or result.shape[-2:] != (dimension, dimension) or not result.size:
        raise ValueError(f"{name} must have shape (...,{dimension},{dimension}) with a nonempty batch")
    tolerance = 1e-12 * np.maximum(1., np.max(np.abs(result), axis=(-2, -1)))
    if np.any(np.max(np.abs(result-result.swapaxes(-1, -2)), axis=(-2, -1)) > tolerance):
        raise ValueError(f"{name} must be symmetric")
    symmetric = (result + result.swapaxes(-1, -2)) / 2
    if np.any(np.linalg.eigvalsh(symmetric)[..., 0] < -tolerance):
        raise ValueError(f"{name} must be positive semidefinite")
    return symmetric
