"""Input bounds and exact cumulative-acceleration velocity constraints."""
import numpy as np
from scipy.optimize import Bounds, LinearConstraint
from .robot_dynamics import step_schedule


def input_bounds(config):
    n = config.model["horizon"]
    lo = [config.limits["acceleration"][0], config.limits["yaw_rate"][0]]
    hi = [config.limits["acceleration"][1], config.limits["yaw_rate"][1]]
    return Bounds(np.tile(lo, n), np.tile(hi, n))


def velocity_constraint(state, config):
    n, dt = config.model["horizon"], config.model["dt"]
    matrix = np.zeros((n, 2 * n))
    matrix[:, ::2] = np.tril(np.ones((n, n))) * step_schedule(config.model)[None, :]
    lo, hi = config.limits["speed"]
    return LinearConstraint(matrix, lo - state[3], hi - state[3])


def constraint_violation(states, controls, config):
    values = [(np.asarray(states)[:, 3], config.limits["speed"]),
              (np.asarray(controls)[:, 0], config.limits["acceleration"]),
              (np.asarray(controls)[:, 1], config.limits["yaw_rate"])]
    if any(not np.isfinite(v).all() for v, _ in values):
        return float("inf")
    return float(max([0.0] + [float(np.max(np.maximum(b[0] - v, v - b[1]))) for v, b in values]))


def project_controls(controls, speed, config, step_sizes=None):
    """Feasible seed / roundoff repair only; dynamics themselves are unchanged."""
    out = np.array(controls, dtype=float, copy=True)
    h = step_schedule(config.model)[:len(out)] if step_sizes is None else np.asarray(step_sizes, dtype=float)
    if h.shape != (len(out),) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('one finite positive duration per projected control is required')
    for u, dt in zip(out, h):
        lo = max(config.limits["acceleration"][0], (config.limits["speed"][0] - speed) / dt)
        hi = min(config.limits["acceleration"][1], (config.limits["speed"][1] - speed) / dt)
        u[0] = np.clip(u[0], lo, hi)
        u[1] = np.clip(u[1], *config.limits["yaw_rate"])
        speed += u[0] * dt
    return out
