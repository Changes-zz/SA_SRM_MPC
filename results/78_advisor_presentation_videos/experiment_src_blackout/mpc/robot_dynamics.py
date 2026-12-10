"""Task §5.2 explicit Euler unicycle dynamics. Never clip or wrap states."""
import numpy as np


def step(state, control, dt):
    state = np.asarray(state, dtype=float)
    control = np.asarray(control, dtype=float)
    if state.shape != (4,) or control.shape != (2,):
        raise ValueError("expected state (4,) and control (2,)")
    if not np.isfinite(state).all() or not np.isfinite(control).all() or not np.isfinite(dt) or dt <= 0:
        raise ValueError("state/control must be finite and dt positive")
    x, y, psi, v = state
    a, omega = control
    return np.array([x + v * np.cos(psi) * dt,
                     y + v * np.sin(psi) * dt, psi + omega * dt, v + a * dt])


def rollout(state, controls, dt):
    """Return (N+1, 4), including current state at index 0."""
    controls = np.asarray(controls, dtype=float)
    if controls.ndim != 2 or controls.shape[1] != 2:
        raise ValueError("expected controls (N, 2)")
    states = np.empty((len(controls) + 1, 4))
    states[0] = state
    for k, control in enumerate(controls):
        states[k + 1] = step(states[k], control, dt)
    return states


def velocity_vector(state):
    return state[3] * np.array([np.cos(state[2]), np.sin(state[2])])
