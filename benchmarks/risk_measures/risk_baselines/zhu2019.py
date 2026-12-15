"""Circular 2D specialization of the Gaussian chance constraint."""
import numpy as np
from scipy.special import erfinv, expit


def margin_and_gradient(position, mean, covariance, radius, delta=0.03):
    """Return a margin in metres and its position gradient, with broadcasting."""
    if not 0 < delta < 0.5:
        raise ValueError("delta must be between 0 and 0.5")
    relative = np.asarray(position, dtype=float) - np.asarray(mean, dtype=float)
    covariance = np.asarray(covariance, dtype=float)
    distance = np.sqrt(np.sum(relative * relative, axis=-1) + 1e-18)
    direction = relative / distance[..., None]
    sigma_a = np.einsum('...ij,...j->...i', covariance, direction)
    variance = np.sum(direction * sigma_a, axis=-1)
    std = np.sqrt(np.maximum(variance, 0.) + 1e-12)
    coefficient = np.sqrt(2.) * erfinv(1. - 2. * delta)
    margin = distance - np.asarray(radius) - coefficient * std
    # Retain the exact derivative of the epsilon-regularized distance.
    gradient = direction - coefficient * (sigma_a - variance[..., None] * direction) / (distance * std)[..., None]
    return margin, gradient


def potential_and_gradient(position, mean, radius, weight=0.6, lam=10., buffer=1.4):
    """Return per-obstacle sigmoid potential and its position gradient."""
    relative = np.asarray(position, dtype=float) - np.asarray(mean, dtype=float)
    radius = np.asarray(radius, dtype=float)
    if np.any(radius <= 0):
        raise ValueError("radius must be positive")
    distance = np.sqrt(np.sum(relative * relative, axis=-1) + 1e-18)
    phi = expit(-lam * (distance / radius - buffer))
    value = weight * phi ** 2
    derivative = -2. * weight * lam * phi ** 2 * (1. - phi) / radius
    return value, derivative[..., None] * relative / distance[..., None]
