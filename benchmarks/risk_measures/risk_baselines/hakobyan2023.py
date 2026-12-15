"""Ellipse formulation of the SDP (15) moment-relaxed upper bound.

The SDP is an upper bound on Wasserstein DR-CVaR, not its exact value. The
closed form computes the SDP value without the paper's neural approximation.
"""
import numpy as np


def ellipse_distance_and_gradient(position, mean, covariance, alpha=.95):
    """Signed outside distance and C1-matched interior surrogate, broadcastable."""
    if not 0 < alpha < 1:
        raise ValueError('alpha must be in (0,1)')
    cov = np.asarray(covariance, float)
    eig, Q = np.linalg.eigh(cov)
    if np.any(eig < -1e-10):
        raise ValueError('covariance must be positive semidefinite')
    axes = np.sqrt(alpha / (1 - alpha) * np.maximum(eig, 0.))
    a = np.maximum(axes, 1e-12)
    m = np.einsum('...ji,...j->...i', Q, np.asarray(position) - np.asarray(mean))
    a2 = a * a
    rho = np.sqrt(np.sum(m*m/a2, axis=-1))
    outside = rho > 1.
    # Monotone secular equation. Bisection is robust at principal axes and
    # degeneracies, including an ellipse reduced to a point or line segment.
    lo = np.zeros_like(rho)
    hi = np.linalg.norm(a * m, axis=-1) + np.max(a2, axis=-1) + 1.
    t = np.where(outside, (lo + hi) / 2, 0.)
    for _ in range(40):
        denom = t[..., None] + a2
        terms = (a*m/denom)**2
        f = np.sum(terms, axis=-1) - 1.
        active = outside & (np.abs(f) > 1e-13) & ((hi-lo) > 1e-13)
        if not np.any(active):
            break
        lo = np.where(active & (f > 0.), t, lo)
        hi = np.where(active & (f <= 0.), t, hi)
        derivative = -2*np.sum(terms/denom, axis=-1)
        candidate = t - f / np.minimum(derivative, -1e-300)
        valid = (candidate > lo) & (candidate < hi) & np.isfinite(candidate)
        t = np.where(active, np.where(valid, candidate, (lo+hi)/2), t)
    nearest = a2 * m / (t[..., None] + a2)
    diff = m - nearest
    distance = np.linalg.norm(diff, axis=-1)
    exterior_grad = diff / np.maximum(distance[..., None], 1e-300)
    # (rho - 1)/||grad rho||, with its exact derivative, agrees in value
    # and normal derivative at the boundary. At the center it is regularized.
    h = np.linalg.norm(m / a2, axis=-1)
    safe_rho, safe_h = np.maximum(rho, 1e-15), np.maximum(h, 1e-15)
    inside_distance = (rho*rho-rho) / safe_h
    drho = m / (a2 * safe_rho[..., None])
    dh = m / (a2*a2*safe_h[..., None])
    interior_grad = ((2*rho-1)/safe_h)[..., None]*drho - ((rho*rho-rho)/(safe_h*safe_h))[..., None]*dh
    center = rho < 1e-14
    inside_distance = np.where(center, -np.min(a, axis=-1), inside_distance)
    interior_grad = np.where(center[..., None], 0., interior_grad)
    signed = np.where(outside, distance, inside_distance)
    grad = np.einsum('...ij,...j->...i', Q, np.where(outside[..., None], exterior_grad, interior_grad))
    return signed, grad


def margin_and_gradient(position, mean, covariance, radius, alpha=.95, theta=.01, delta_ratio=.01):
    if theta < 0 or not 0 <= delta_ratio < 1:
        raise ValueError('invalid theta or delta_ratio')
    distance, grad = ellipse_distance_and_gradient(position, mean, covariance, alpha)
    return distance - theta / np.sqrt(1-alpha) - np.asarray(radius)*np.sqrt(1-delta_ratio), grad


def dr_risk_map_value(position, mean, covariance, radius, alpha=.95, theta=.01):
    distance, _ = ellipse_distance_and_gradient(position, mean, covariance, alpha)
    outside = np.maximum(distance, 0.)
    return np.maximum(0., np.asarray(radius)**2 - np.maximum(0., outside-theta/np.sqrt(1-alpha))**2)
