"""Task §5.2 explicit Euler unicycle dynamics. Never clip or wrap states."""
import numpy as np


def step_schedule(model_cfg):
    """Opt-in grid; the three executable controls remain exactly 0.10 s."""
    n = model_cfg['horizon']
    if 'dt_schedule' not in model_cfg:
        return np.full(n, float(model_cfg['dt']))
    h = np.asarray(model_cfg['dt_schedule'], dtype=float)
    if (h.shape != (n,) or n < 3 or not np.isfinite(h).all() or np.any(h <= 0) or
            np.any(np.abs(h[:3]-.1) > 1e-12) or
            np.any(np.abs(h/.1-np.rint(h/.1)) > 1e-12)):
        raise ValueError('dt_schedule must have N positive 0.10 s multiples and first three steps 0.10 s')
    return h.copy()


def shift_indices(model_cfg):
    """Advance the original warm-start by 0.10 s on physical midpoint times."""
    h = step_schedule(model_cfg)
    if np.all(h == h[0]):
        return np.minimum(np.arange(len(h))+1, len(h)-1)
    edges = np.r_[0., np.cumsum(h)]
    query = edges[:-1]+.5*h+.1
    return np.minimum(np.searchsorted(edges, query+1e-12, side='right')-1, len(h)-1)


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
    h = np.full(len(controls), float(dt)) if np.ndim(dt) == 0 else np.asarray(dt, dtype=float)
    if h.shape != (len(controls),) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('expected one finite positive step per control')
    for k, control in enumerate(controls):
        states[k + 1] = step(states[k], control, h[k])
    return states


def velocity_vector(state):
    return state[3] * np.array([np.cos(state[2]), np.sin(state[2])])


def shift_warm_start(values, model_cfg):
    """Interpolate the old plan at new physical midpoints after 0.10 s.

    Uniform grids retain the original exact array shift, including its tail.
    Interpolation is an initial guess only and is projected before solving.
    """
    h = step_schedule(model_cfg)
    values = np.asarray(values, dtype=float)
    if values.shape[0] != len(h):
        raise ValueError('one warm-start value per knot is required')
    if np.all(h == h[0]):
        return values[np.minimum(np.arange(len(h))+1, len(h)-1)].copy()
    mid = np.r_[0., np.cumsum(h[:-1])]+.5*h
    query = mid+.1
    flat = values.reshape(len(h), -1)
    out = np.column_stack([np.interp(query, mid, flat[:,j]) for j in range(flat.shape[1])])
    return out.reshape(values.shape)
