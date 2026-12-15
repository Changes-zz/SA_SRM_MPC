"""Empirical CVaR of distance-to-safety loss for circular obstacles."""
import numpy as np


def cvar_weights(count, alpha=0.95):
    if count < 1 or not 0 <= alpha < 1:
        raise ValueError("count must be positive and 0 <= alpha < 1")
    i = np.arange(1, count + 1, dtype=float)
    return np.maximum(0., i / count - np.maximum((i - 1.) / count, alpha)) / (1. - alpha)


def empirical_cvar(losses, alpha=0.95):
    losses = np.asarray(losses, dtype=float)
    return np.sum(np.sort(losses, axis=-1) * cvar_weights(losses.shape[-1], alpha), axis=-1)


def margin_and_gradient(position, samples, radius, alpha=0.95, delta=0.02):
    """Return the empirical CVaR margin and a piecewise position gradient."""
    relative = np.asarray(position, dtype=float)[..., None, :] - np.asarray(samples, dtype=float)
    distance = np.linalg.norm(relative, axis=-1)
    losses = np.maximum(0., np.asarray(radius)[..., None] - distance)
    order = np.argsort(losses, axis=-1, kind='stable')
    weights = cvar_weights(losses.shape[-1], alpha)
    sorted_loss = np.take_along_axis(losses, order, axis=-1)
    grad_loss = np.where((losses > 0.)[..., None], -relative / np.maximum(distance, 1e-9)[..., None], 0.)
    sorted_gradient = np.take_along_axis(grad_loss, order[..., None], axis=-2)
    return delta - np.sum(sorted_loss * weights, axis=-1), -np.sum(sorted_gradient * weights[..., None], axis=-2)
