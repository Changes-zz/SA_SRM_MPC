"""Task §4.3–4.4 exponential spectral function and exact bin integrals."""
import numpy as np
from ._validation import finite_array, scalar, count


def spectral_function(theta, quantiles):
    theta = scalar(theta, "theta")
    u = finite_array(quantiles, "quantiles")
    if np.any((u < 0) | (u > 1)):
        raise ValueError("quantiles must lie in [0,1]")
    if theta <= np.finfo(float).eps:
        # Continuous theta=0 limit, indistinguishable at float64 precision here.
        return np.ones_like(u)
    return theta * np.exp(theta*(u-1)) / (-np.expm1(-theta))


def spectral_weights(theta, sample_count):
    theta, m = scalar(theta, "theta"), count(sample_count, "sample_count")
    if theta <= np.finfo(float).eps:
        return np.full(m, 1./m)
    upper = np.arange(1, m+1, dtype=float)/m
    # Equivalent to [exp(theta*m/M)-exp(theta*(m-1)/M)]/(exp(theta)-1).
    # Nonpositive exponent arguments and expm1 avoid overflow/cancellation.
    return np.exp(theta*(upper-1)) * (-np.expm1(-theta/m)) / (-np.expm1(-theta))


def spectral_risk(losses, weights):
    losses, weights = finite_array(losses, "losses"), finite_array(weights, "weights")
    if losses.ndim != 1 or not len(losses) or weights.shape != losses.shape:
        raise ValueError("losses and weights must have matching nonempty (M,) shapes")
    if np.any(weights < 0) or not np.isclose(weights.sum(), 1., atol=1e-12, rtol=0):
        raise ValueError("weights must be nonnegative and sum to one")
    return float(np.dot(np.sort(losses), weights))
