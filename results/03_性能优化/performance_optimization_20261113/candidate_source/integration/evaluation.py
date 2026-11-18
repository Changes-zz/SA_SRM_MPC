"""Exact batched adapter for Stage 3 formulas plus piecewise derivatives.

All formulas and parameters match the protected risk module; independent tests
compare values with risk.monte_carlo.evaluate_candidate and central differences.
"""
import numpy as np
from scipy.special import expit
from scipy.stats import chi2
from mpc.robot_dynamics import rollout
from mpc.mpc_objective import goal_cost, control_cost


def rollout_sensitivities(state, controls, dt):
    states = rollout(state, controls, dt)
    return states, _state_sensitivities(states, controls, dt)


def _state_sensitivities(states, controls, dt):
    """Existing derivative recurrence, reusing an already computed rollout."""
    n = len(controls)
    sensitivity = np.zeros((n+1, 4, 2*n))
    for k in range(n):
        psi, v = states[k, 2:]
        f = np.eye(4)
        f[0, 2], f[0, 3] = -v*np.sin(psi)*dt, np.cos(psi)*dt
        f[1, 2], f[1, 3] = v*np.cos(psi)*dt, np.sin(psi)*dt
        sensitivity[k+1] = f @ sensitivity[k]
        sensitivity[k+1, 2, 2*k+1] += dt
        sensitivity[k+1, 3, 2*k] += dt
    return sensitivity


def batched_risk(states, context, parameters):
    """Return total SRM, per-state derivatives (N,4), losses and risks."""
    total, losses, risks, intermediates = _risk_values(states, context, parameters)
    gradient = _risk_derivatives(states, context, parameters, intermediates)
    return total, gradient, losses, risks


def _risk_values(states, context, parameters):
    """Candidate-dependent SRM values and reusable derivative intermediates."""
    n = len(states)-1
    if context is None:
        return 0., np.empty((0, n, 0)), np.empty((0, n)), None
    future = states[1:]
    psi, speed = future[:, 2], future[:, 3]
    heading = np.column_stack([np.cos(psi), np.sin(psi)])
    velocity = speed[:, None]*heading
    relative = future[None, :, None, :2]-context.samples[..., :2]
    distance = np.linalg.norm(relative, axis=-1)
    denominator = np.maximum(distance, parameters["direction_epsilon"])
    direction = relative/denominator[..., None]
    dv = velocity[None, :, None, :]-context.samples[..., 2:]
    signed = -np.sum(direction*dv, axis=-1)
    closing = np.maximum(signed, 0)
    gap = distance-parameters["robot_radius"]-parameters["obstacle_radius"]
    proximity = expit((parameters["d_safe"]-gap)/parameters["h"])
    vref = parameters["v_ref"]
    fraction = (closing/np.hypot(closing, vref))**2
    amplification = 1+parameters["kappa"]*fraction
    losses = proximity*amplification
    order = np.argsort(losses, axis=-1)
    risks = np.sum(np.take_along_axis(losses, order, axis=-1)*context.weights, axis=-1)
    intermediates = (psi, speed, heading, relative, distance, denominator, direction,
                     dv, signed, closing, proximity, amplification, order)
    return float(risks.sum()), losses, risks, intermediates


def _risk_derivatives(states, context, parameters, intermediates):
    """Existing piecewise derivative formulas; no new Jacobian or smoothing."""
    n = len(states)-1
    if context is None:
        return np.zeros((n, 4))
    (psi, speed, heading, relative, distance, denominator, direction,
     dv, signed, closing, proximity, amplification, order) = intermediates
    unit = np.divide(relative, distance[..., None], out=np.zeros_like(relative), where=distance[..., None] > 0)
    active = signed > 0
    vref = parameters["v_ref"]
    ranked_weights = np.empty_like(context.weights)
    np.put_along_axis(ranked_weights, order, context.weights, axis=-1)
    # Derivative of regularized n=r/max(||r||,eps), with no formula smoothing.
    dc_position = -dv/denominator[..., None]
    ordinary = distance >= parameters["direction_epsilon"]
    dc_position += np.where(ordinary[..., None], direction*np.sum(direction*dv, axis=-1)[..., None]/denominator[..., None], 0)
    dc_position *= active[..., None]
    dc_velocity = -direction*active[..., None]
    derivative_fraction = 2*closing*vref**2/(closing**2+vref**2)**2
    coefficient = proximity*parameters["kappa"]*derivative_fraction
    dp = -proximity[..., None]*(1-proximity[..., None])/parameters["h"]*unit*amplification[..., None] + coefficient[..., None]*dc_position
    dv_loss = coefficient[..., None]*dc_velocity
    dp_risk = np.sum(ranked_weights[..., None]*dp, axis=(0, 2))
    dv_risk = np.sum(ranked_weights[..., None]*dv_loss, axis=(0, 2))
    gradient = np.zeros((n, 4))
    gradient[:, :2] = dp_risk
    gradient[:, 2] = np.sum(dv_risk*(speed[:, None]*np.column_stack([-np.sin(psi), np.cos(psi)])), axis=-1)
    gradient[:, 3] = np.sum(dv_risk*heading, axis=-1)
    return gradient


def required_clearance(context, config):
    if context is None:
        return np.empty((0, config["base"].model["horizon"]))
    loss, safety = config["loss"], config["safety"]
    buffer = np.sqrt(chi2.ppf(1-safety["delta"], 2))*context.sigma
    return loss["robot_radius"]+loss["obstacle_radius"]+safety["d_min"]+buffer


class CycleProblem:
    """Cache values/intermediates at one point; compute derivatives on demand."""
    def __init__(self, state, goal, previous_control, context, config):
        self.state, self.goal, self.previous = np.asarray(state), np.asarray(goal), np.asarray(previous_control)
        self.context, self.config = context, config
        self.n = config["base"].model["horizon"]
        self.no = 0 if context is None else context.samples.shape[0]
        self.clearance = required_clearance(context, config)
        self.last_x, self.last_value = None, None
        self.evaluations = 0

    def evaluate(self, x):
        """Preserve the complete original result for callers requesting it."""
        value = self.evaluate_values(x)
        if "gradient" not in value:
            self._complete_derivatives(value)
        return value

    def evaluate_values(self, x):
        """SLSQP line-search values without unused sensitivity/Jacobian work."""
        if self.last_x is not None and np.array_equal(x, self.last_x):
            return self.last_value
        self.evaluations += 1
        cfg, base, n = self.config, self.config["base"], self.n
        controls = np.asarray(x[:2*n]).reshape(n, 2)
        slack = np.asarray(x[2*n:]).reshape(self.no, n)
        states = rollout(self.state, controls, base.model["dt"])
        jg = goal_cost(states, self.goal, base.cost["goal_weight"])
        jc = control_cost(controls, self.previous, base.cost["control_diagonal"], base.cost["change_diagonal"])
        jr, losses, risks, self._risk_intermediates = _risk_values(states, self.context, cfg["loss"])
        js = cfg["safety"]["slack_weight"]*np.sum(slack**2)
        delta = states[None, 1:, :2]-self.context.mean_states[..., :2] if self.no else np.empty((0, n, 2))
        distance = np.linalg.norm(delta, axis=-1)
        constraint = distance-self.clearance+slack
        self._geometry_intermediates = delta, distance
        value = {"objective": float(jg+jc+cfg["risk"]["weight"]*jr+js),
                 "goal_cost": jg, "control_cost": jc, "risk_cost": jr, "slack_cost": float(js),
                 "states": states, "controls": controls, "slack": slack, "losses": losses, "risks": risks,
                 "constraint": constraint.ravel()}
        self.last_x, self.last_value = np.array(x, copy=True), value
        return value

    def _complete_derivatives(self, value):
        cfg, base, n = self.config, self.config["base"], self.n
        states, controls, slack = value["states"], value["controls"], value["slack"]
        sensitivity = _state_sensitivities(states, controls, base.model["dt"])
        risk_gradient = _risk_derivatives(states, self.context, cfg["loss"], self._risk_intermediates)
        state_gradient = cfg["risk"]["weight"]*risk_gradient
        state_gradient[:, :2] += 2*base.cost["goal_weight"]*(states[1:, :2]-self.goal)
        control_gradient = np.einsum("ni,nij->j", state_gradient, sensitivity[1:])
        changes = np.diff(np.vstack([self.previous, controls]), axis=0)
        effort = 2*controls*np.array(base.cost["control_diagonal"])
        smooth = 2*changes*np.array(base.cost["change_diagonal"])
        effort += smooth
        effort[:-1] -= smooth[1:]
        control_gradient += effort.ravel()
        objective_gradient = np.r_[control_gradient, 2*cfg["safety"]["slack_weight"]*slack.ravel()]
        delta, distance = self._geometry_intermediates
        unit = np.divide(delta, distance[..., None], out=np.zeros_like(delta), where=distance[..., None] > 0)
        geometry_jac = np.einsum("jni,nik->jnk", unit, sensitivity[1:, :2]).reshape(self.no*n, 2*n)
        constraint_jac = np.column_stack([geometry_jac, np.eye(self.no*n)])
        value.update(gradient=objective_gradient, constraint_jac=constraint_jac)
