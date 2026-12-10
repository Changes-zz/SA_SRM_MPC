"""Finalize physical warm-start interpolation and backward-compatible telemetry."""
from prepare import SRC
p=SRC/'mpc/robot_dynamics.py';s=p.read_text()
if 'def shift_warm_start(' not in s:
 s+='''\n\ndef shift_warm_start(values, model_cfg):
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
'''
p.write_text(s)
p=SRC/'mpc/mpc_solver.py';s=p.read_text().replace('step_schedule, shift_indices','step_schedule, shift_indices, shift_warm_start').replace('self._last_controls[shift_indices(cfg.model)]','shift_warm_start(self._last_controls, cfg.model)');p.write_text(s)
p=SRC/'integration/solver.py';s=p.read_text().replace('step_schedule, shift_indices','step_schedule, shift_indices, shift_warm_start').replace('self.last_slack[:, shift_indices(base.model)]','shift_warm_start(self.last_slack.T, base.model).T');p.write_text(s)
p=SRC/'sa_srm_mpc_ros/worker.py';s=p.read_text().replace("solver_elapsed=out['solve_seconds']","solver_elapsed=out.get('solve_seconds')");p.write_text(s)
