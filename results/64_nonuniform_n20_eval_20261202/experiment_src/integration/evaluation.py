"""Exact batched adapter for Stage 3 formulas plus piecewise derivatives.

All formulas and parameters match the protected risk module; independent tests
compare values with risk.monte_carlo.evaluate_candidate and central differences.
"""
import numpy as np
from scipy.special import expit, logsumexp
from scipy.stats import chi2
from mpc.robot_dynamics import rollout, step_schedule
from mpc.mpc_objective import goal_cost, control_cost


def _uniform_rollout_sensitivities(state, controls, dt):
    state = np.asarray(state, dtype=float)
    controls = np.asarray(controls, dtype=float)
    n = len(controls)
    if state.shape != (4,) or controls.ndim != 2 or controls.shape[1] != 2:
        raise ValueError("expected state (4,) and controls (N, 2)")
    if not np.isfinite(state).all() or not np.isfinite(controls).all() or not np.isfinite(dt) or dt <= 0:
        raise ValueError("state/control must be finite and dt positive")
    states = np.empty((n+1, 4))
    states[0] = state
    psi = np.empty(n+1)
    v = np.empty(n+1)
    psi[0] = state[2]
    v[0] = state[3]
    if n:
        np.cumsum(controls[:, 1], out=psi[1:])
        psi[1:] *= dt
        psi[1:] += state[2]
        np.cumsum(controls[:, 0], out=v[1:])
        v[1:] *= dt
        v[1:] += state[3]
        cos_p = np.cos(psi[:-1])
        sin_p = np.sin(psi[:-1])
        v_cos = v[:-1] * cos_p
        v_sin = v[:-1] * sin_p
        states[1:, 0] = state[0] + np.cumsum(v_cos) * dt
        states[1:, 1] = state[1] + np.cumsum(v_sin) * dt
        states[1:, 2] = psi[1:]
        states[1:, 3] = v[1:]
    sensitivity = np.zeros((n+1, 4, 2*n))
    if n:
        tril_strict = np.tril(np.ones((n, n), dtype=bool), k=-1)
        tril_incl = np.tril(np.ones((n, n), dtype=bool), k=0)
        sensitivity[1:, 2, 1::2] = np.where(tril_incl, dt, 0.)
        sensitivity[1:, 3, 0::2] = np.where(tril_incl, dt, 0.)
        dt2 = dt * dt
        c_cs = np.concatenate(([0.], np.cumsum(cos_p)))
        s_cs = np.concatenate(([0.], np.cumsum(sin_p)))
        vc_cs = np.concatenate(([0.], np.cumsum(v_cos)))
        vs_cs = np.concatenate(([0.], np.cumsum(v_sin)))
        # For step k (1..n) and control j (0..k-2): sum_{m=j+1}^{k-1} term[m]
        k_idx = np.arange(1, n+1)[:, None]
        j1_idx = np.arange(1, n+1)[None, :]
        sensitivity[1:, 0, 0::2] = np.where(tril_strict, (c_cs[k_idx] - c_cs[j1_idx]) * dt2, 0.)
        sensitivity[1:, 0, 1::2] = np.where(tril_strict, -(vs_cs[k_idx] - vs_cs[j1_idx]) * dt2, 0.)
        sensitivity[1:, 1, 0::2] = np.where(tril_strict, (s_cs[k_idx] - s_cs[j1_idx]) * dt2, 0.)
        sensitivity[1:, 1, 1::2] = np.where(tril_strict, (vc_cs[k_idx] - vc_cs[j1_idx]) * dt2, 0.)
    return states, sensitivity


def rollout_sensitivities(state, controls, dt):
    """Exact chain rule, including each column's own control duration h_j."""
    controls = np.asarray(controls, dtype=float)
    n = len(controls)
    h = np.full(n, float(dt)) if np.ndim(dt) == 0 else np.asarray(dt, dtype=float)
    if h.shape != (n,) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('invalid time grid')
    if not n or np.all(h == h[0]):
        return _uniform_rollout_sensitivities(state, controls, float(h[0]) if n else .1)
    state = np.asarray(state, dtype=float)
    if state.shape != (4,) or controls.shape != (n, 2) or not np.isfinite(state).all() or not np.isfinite(controls).all():
        raise ValueError('invalid state or controls')
    psi = np.r_[state[2], state[2]+np.cumsum(controls[:, 1]*h)]
    v = np.r_[state[3], state[3]+np.cumsum(controls[:, 0]*h)]
    c, si = np.cos(psi[:-1]), np.sin(psi[:-1])
    states = np.empty((n+1, 4));states[0] = state
    states[1:, 0] = state[0]+np.cumsum(v[:-1]*c*h)
    states[1:, 1] = state[1]+np.cumsum(v[:-1]*si*h)
    states[1:, 2], states[1:, 3] = psi[1:], v[1:]
    sensitivity = np.zeros((n+1, 4, 2*n))
    incl = np.tril(np.ones((n,n), dtype=bool))
    strict = np.tril(np.ones((n,n), dtype=bool), k=-1)
    sensitivity[1:, 2, 1::2] = np.where(incl, h[None, :], 0.)
    sensitivity[1:, 3, 0::2] = np.where(incl, h[None, :], 0.)
    k = np.arange(1,n+1)[:,None];j = np.arange(1,n+1)[None,:]
    for component, columns, values, sign in [(0,0,c,1),(0,1,v[:-1]*si,-1),(1,0,si,1),(1,1,v[:-1]*c,1)]:
        cumulative = np.r_[0., np.cumsum(h*values)]
        sensitivity[1:, component, columns::2] = np.where(strict, sign*(cumulative[k]-cumulative[j])*h[None,:],0.)
    return states, sensitivity


def batched_risk(states, context, parameters, obstacle_radii=None):
    """Return total SRM, per-state derivatives (N,4), losses and risks."""
    n = len(states)-1
    if context is None:
        return 0., np.zeros((n, 4)), np.empty((0, n, 0)), np.empty((0, n))
    future = states[1:]
    psi, speed = future[:, 2], future[:, 3]
    cos_p, sin_p = np.cos(psi), np.sin(psi)
    vx, vy = speed * cos_p, speed * sin_p
    samples = context.samples
    rx = future[None, :, None, 0] - samples[..., 0]
    ry = future[None, :, None, 1] - samples[..., 1]
    distance = np.sqrt(rx * rx + ry * ry)
    pos_dist = distance > 0
    inv_dist = np.where(pos_dist, 1.0 / np.where(pos_dist, distance, 1.0), 0.0)
    ux = rx * inv_dist
    uy = ry * inv_dist
    eps = parameters["direction_epsilon"]
    denominator = np.maximum(distance, eps)
    inv_denom = 1.0 / denominator
    dx_dir = rx * inv_denom
    dy_dir = ry * inv_denom
    dvx = vx[None, :, None] - samples[..., 2]
    dvy = vy[None, :, None] - samples[..., 3]
    dot = dx_dir * dvx + dy_dir * dvy
    signed = -dot
    active = signed > 0
    closing = np.where(active, signed, 0.0)
    radii = parameters["obstacle_radius"] if obstacle_radii is None else np.asarray(obstacle_radii)[:, None, None]
    gap = distance - (parameters["robot_radius"] + radii)
    inv_h = 1.0 / parameters["h"]
    proximity = expit((parameters["d_safe"] - gap) * inv_h)
    vref = parameters["v_ref"]
    vref2 = vref * vref
    c2 = closing * closing
    denom_v = c2 + vref2
    fraction = c2 / denom_v
    kappa = parameters["kappa"]
    amplification = 1.0 + kappa * fraction
    losses = proximity * amplification
    order = np.argsort(losses, axis=-1)
    no, _, m = losses.shape
    i0 = np.arange(no)[:, None, None]
    i1 = np.arange(n)[None, :, None]
    sorted_losses = losses[i0, i1, order]
    risks = np.sum(sorted_losses * context.weights, axis=-1)
    ranked_weights = np.empty_like(context.weights)
    ranked_weights[i0, i1, order] = context.weights
    # Derivative of regularized n=r/max(||r||,eps), with no formula smoothing.
    ordinary = distance >= eps
    dot_over_denom = np.where(ordinary, dot * inv_denom, 0.0)
    dcp_x = np.where(active, (-dvx * inv_denom + dx_dir * dot_over_denom), 0.0)
    dcp_y = np.where(active, (-dvy * inv_denom + dy_dir * dot_over_denom), 0.0)
    dcv_x = np.where(active, -dx_dir, 0.0)
    dcv_y = np.where(active, -dy_dir, 0.0)
    derivative_fraction = (2.0 * closing * vref2) / (denom_v * denom_v)
    coefficient = proximity * (kappa * derivative_fraction)
    prox_term = -proximity * (1.0 - proximity) * inv_h * amplification
    w = ranked_weights
    dp_x = np.sum(w * (prox_term * ux + coefficient * dcp_x), axis=(0, 2))
    dp_y = np.sum(w * (prox_term * uy + coefficient * dcp_y), axis=(0, 2))
    dv_x = np.sum(w * (coefficient * dcv_x), axis=(0, 2))
    dv_y = np.sum(w * (coefficient * dcv_y), axis=(0, 2))
    gradient = np.empty((n, 4))
    gradient[:, 0] = dp_x
    gradient[:, 1] = dp_y
    gradient[:, 2] = speed * (-sin_p * dv_x + cos_p * dv_y)
    gradient[:, 3] = cos_p * dv_x + sin_p * dv_y
    return float(risks.sum()), gradient, losses, risks


def required_clearance(context, config, obstacle_radii=None):
    if context is None:
        return np.empty((0, config["base"].model["horizon"]))
    loss, safety = config["loss"], config["safety"]
    buffer = np.sqrt(chi2.ppf(1-safety["delta"], 2))*context.sigma
    radius = loss["obstacle_radius"] if obstacle_radii is None else np.asarray(obstacle_radii)[:, None]
    return loss["robot_radius"]+radius+safety["d_min"]+buffer


def static_segment_clearance(states, obstacles, robot_radius, d_min):
    """Signed continuous clearance of every Euler segment to each circle."""
    obstacles = np.asarray(obstacles, dtype=float).reshape(-1, 3)
    if not len(obstacles):
        return np.empty((0, len(states)-1))
    start = states[None, :-1, :2] - obstacles[:, None, :2]
    delta = states[None, 1:, :2] - states[None, :-1, :2]
    squared = np.sum(delta*delta, axis=-1)
    alpha = np.clip(np.divide(-np.sum(start*delta, axis=-1), squared,
                              out=np.zeros_like(start[..., 0]), where=squared > 0), 0., 1.)
    nearest = start + alpha[..., None]*delta
    return np.linalg.norm(nearest, axis=-1) - robot_radius - obstacles[:, None, 2] - d_min


def conservative_softmin(gaps, jacobian, error_bound=.001):
    """Unnormalised KS lower bound, stable even for large signed distances.

    The approximation is conservative by at most error_bound metres. Scaling
    beta with log(M) keeps this bound independent of the number of circles.
    No division by M: a normalised softmin would not be a safe lower bound.
    """
    gaps = np.asarray(gaps, dtype=float)
    m, n = gaps.shape
    if not m:
        return np.empty(0), np.empty((0, jacobian.shape[-1]))
    beta = max(100., np.log(max(m, 1))/error_bound)
    minimum = gaps.min(axis=0)
    shifted = -beta*(gaps-minimum)
    log_total = logsumexp(shifted, axis=0)
    weights = np.exp(shifted-log_total)
    return minimum-log_total/beta, np.einsum('mn,mnk->nk', weights, jacobian)


class CycleProblem:
    """Cache one evaluation for SLSQP fun/jac/constraint calls at the same point."""
    def __init__(self, state, goal, previous_control, context, config, static_obstacles=(), obstacle_radii=None,
                 *, condense_static=False, condense_dynamic=False):
        self.state, self.goal, self.previous = np.asarray(state), np.asarray(goal), np.asarray(previous_control)
        self.context, self.config = context, config
        self.n = config["base"].model["horizon"]
        self.no = 0 if context is None else context.samples.shape[0]
        self.obstacle_radii = np.full(self.no, config["loss"]["obstacle_radius"], dtype=float) if obstacle_radii is None else np.asarray(obstacle_radii, dtype=float)
        if self.obstacle_radii.shape != (self.no,) or not np.isfinite(self.obstacle_radii).all() or np.any(self.obstacle_radii <= 0):
            raise ValueError("obstacle radii must be a positive finite value for each dynamic obstacle")
        self.static_obstacles = np.asarray(static_obstacles, dtype=float)
        if self.static_obstacles.size == 0:
            self.static_obstacles = np.empty((0, 3))
        if (self.static_obstacles.ndim != 2 or self.static_obstacles.shape[1] != 3 or
                not np.isfinite(self.static_obstacles).all() or np.any(self.static_obstacles[:, 2] <= 0)):
            raise ValueError('static obstacles must be finite (x, y, positive radius) rows')
        self.nstatic = len(self.static_obstacles)
        self.condense_static = condense_static
        self.condense_dynamic = condense_dynamic
        self.ndynamic_variables = 0 if condense_dynamic else self.no*self.n
        self.nstatic_variables = 0 if condense_static else self.nstatic*self.n
        self.static_floor = None
        self.dynamic_floor = None
        self.clearance = required_clearance(context, config, self.obstacle_radii)
        self._eye_ns = (np.zeros((self.no*self.n, 0)) if condense_dynamic else np.eye(self.ndynamic_variables))
        self._eye_static = np.eye(self.nstatic_variables)
        self._zeros_dynamic_static = np.zeros((self.no*self.n, self.nstatic_variables))
        self._zeros_static_dynamic = np.zeros((self.nstatic_variables, self.ndynamic_variables))
        self._control_diag = np.asarray(config["base"].cost["control_diagonal"], dtype=float)
        self._change_diag = np.asarray(config["base"].cost["change_diagonal"], dtype=float)
        self.last_x, self.last_value = None, None
        self.evaluations = 0

    def configure_static_floor(self, upper, hard_gap, no_worsening=False):
        """Translate eliminated slack upper bounds into distance lower bounds."""
        cfg = self.config
        radius = cfg['loss']['robot_radius']+self.static_obstacles[:, None, 2]
        clearance = radius+cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin', .005)
        self.static_floor = np.maximum(clearance-np.asarray(upper), radius+hard_gap)
        if no_worsening:
            initial = np.linalg.norm(self.state[:2]-self.static_obstacles[:, :2], axis=1)
            invaded = initial-radius[:, 0] < cfg['safety']['d_min']
            self.static_floor[invaded, :3] = np.maximum(self.static_floor[invaded, :3], initial[invaded, None]-.0018)
        self.last_x, self.last_value = None, None

    def configure_dynamic_floor(self, upper):
        """Eliminate nonnegative quadratic slack, retaining every upper bound.

        min_s w*s**2 with d-clearance+s>=0 and 0<=s<=upper has
        s*=max(0,clearance-d), feasible iff d>=clearance-upper.
        No dynamic constraint is aggregated or discarded.
        """
        self.dynamic_floor = self.clearance-np.asarray(upper)
        self.last_x, self.last_value = None, None

    def pack(self, controls, slack, static_slack):
        return np.r_[np.asarray(controls).ravel(), [] if self.condense_dynamic else np.asarray(slack).ravel(),
                     [] if self.condense_static else np.asarray(static_slack).ravel()]

    def evaluate(self, x):
        if self.last_x is not None and np.array_equal(x, self.last_x):
            return self.last_value
        self.evaluations += 1
        cfg, base, n = self.config, self.config["base"], self.n
        controls = np.asarray(x[:2*n]).reshape(n, 2)
        dynamic_end = 2*n + self.ndynamic_variables
        if len(x) != dynamic_end+self.nstatic_variables:
            raise ValueError('incorrect decision vector dimension')
        states, sensitivity = rollout_sensitivities(self.state, controls, step_schedule(base.model))
        delta_dynamic = states[None, 1:, :2]-self.context.mean_states[..., :2] if self.no else np.empty((0,n,2))
        distance_dynamic = np.linalg.norm(delta_dynamic, axis=-1)
        slack = (np.maximum(self.clearance-distance_dynamic, 0.) if self.condense_dynamic else
                 np.asarray(x[2*n:dynamic_end]).reshape(self.no, n))
        delta_static = states[None, 1:, :2]-self.static_obstacles[:, None, :2]
        distances_static = np.linalg.norm(delta_static, axis=-1)
        units_static = np.divide(delta_static, distances_static[..., None], out=np.zeros_like(delta_static),
                                 where=distances_static[..., None] > 0)
        distance_jac = np.einsum('mni,nik->mnk', units_static, sensitivity[1:, :2])
        clearance_static = (cfg['loss']['robot_radius']+self.static_obstacles[:, None, 2]+
                            cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin', .005))
        static_slack = (np.maximum(clearance_static-distances_static, 0.) if self.condense_static else
                        np.asarray(x[dynamic_end:]).reshape(self.nstatic, n))
        goal_diff = states[1:, :2] - self.goal
        jg = float(base.cost["goal_weight"] * np.sum(goal_diff * goal_diff))
        changes = np.empty_like(controls)
        changes[0] = controls[0] - self.previous
        changes[1:] = controls[1:] - controls[:-1]
        jc = float(np.sum((controls * controls) * self._control_diag + (changes * changes) * self._change_diag))
        jr, risk_gradient, losses, risks = batched_risk(states, self.context, cfg["loss"], self.obstacle_radii)
        js = float(cfg["safety"]["slack_weight"] * (np.sum(slack * slack) + np.sum(static_slack * static_slack)))
        state_gradient = cfg["risk"]["weight"] * risk_gradient
        state_gradient[:, :2] += (2.0 * base.cost["goal_weight"]) * goal_diff
        control_gradient = np.einsum("ni,nij->j", state_gradient, sensitivity[1:])
        effort = 2.0 * controls * self._control_diag
        smooth = 2.0 * changes * self._change_diag
        effort += smooth
        effort[:-1] -= smooth[1:]
        control_gradient += effort.ravel()
        if self.condense_static:
            control_gradient -= 2.*cfg['safety']['slack_weight']*np.einsum('mn,mnk->k', static_slack, distance_jac)
        units_dynamic = np.divide(delta_dynamic, distance_dynamic[..., None], out=np.zeros_like(delta_dynamic),
                                  where=distance_dynamic[..., None] > 0)
        dynamic_jac = np.einsum('mni,nik->mnk', units_dynamic, sensitivity[1:, :2])
        if self.condense_dynamic:
            control_gradient -= 2.*cfg['safety']['slack_weight']*np.einsum('mn,mnk->k', slack, dynamic_jac)
        objective_gradient = np.r_[control_gradient, [] if self.condense_dynamic else (2.0 * cfg["safety"]["slack_weight"]) * slack.ravel(),
                                   [] if self.condense_static else (2.0 * cfg["safety"]["slack_weight"]) * static_slack.ravel()]
        if self.no:
            if self.condense_dynamic and self.dynamic_floor is None:
                raise ValueError('configure dynamic distance floor before evaluation')
            constraint = (distance_dynamic-self.dynamic_floor if self.condense_dynamic else
                          distance_dynamic-self.clearance+slack)
            geometry_jac = dynamic_jac.reshape(self.no*n, 2*n)
            constraint_jac = np.hstack((geometry_jac, self._eye_ns, self._zeros_dynamic_static))
        else:
            constraint = np.empty((0, n))
            constraint_jac = np.empty((0, 2*n + self.nstatic_variables))
        if len(self.static_obstacles):
            # Smooth knot constraints during optimization. Executable plans
            # receive a separate zero-slack continuous segment check.
            if self.condense_static:
                if self.static_floor is None:
                    raise ValueError('configure static distance floor before evaluation')
                static_constraint, jac = conservative_softmin(distances_static-self.static_floor, distance_jac)
                static_jac = np.hstack((jac, np.zeros((n, self.ndynamic_variables))))
            else:
                static_constraint = (distances_static-clearance_static+static_slack).ravel()
                jac = distance_jac.reshape(-1, 2*n)
                static_jac = np.hstack((jac, self._zeros_static_dynamic, self._eye_static))
            constraint = np.r_[constraint.ravel(), static_constraint]
            constraint_jac = np.vstack((constraint_jac, static_jac))
        value = {"objective": float(jg+jc+cfg["risk"]["weight"]*jr+js), "gradient": objective_gradient,
                 "goal_cost": jg, "control_cost": jc, "risk_cost": jr, "slack_cost": js,
                 "dynamic_slack_cost": float(cfg["safety"]["slack_weight"] * np.sum(slack*slack)),
                 "static_slack_cost": float(cfg["safety"]["slack_weight"] * np.sum(static_slack*static_slack)),
                 "weighted_risk_cost": float(cfg["risk"]["weight"] * jr), "clearance": self.clearance,
                 "states": states, "controls": controls, "slack": slack, "static_slack": static_slack,
                 "losses": losses, "risks": risks,
                 "constraint": constraint.ravel(), "constraint_jac": constraint_jac}
        self.last_x, self.last_value = np.array(x, copy=True), value
        return value
