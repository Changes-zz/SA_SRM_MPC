"""Stage 1 SLSQP with an exact objective gradient; original solver remains intact.

The rollout sensitivity recurrence matches the unicycle linearization used by
Stage 4, but has no dependence on risk, obstacles, or slack variables.
"""
from dataclasses import dataclass
from time import perf_counter

import numpy as np
from scipy.optimize import minimize

from .constraints import constraint_violation, input_bounds, project_controls, velocity_constraint
from .mpc_objective import control_cost, goal_cost, objective
from .mpc_solver import MPCResult, MPCSolver
from .robot_dynamics import rollout, step_schedule


class Stage1Evaluation:
    """Single-point owned cache for objective and its exact gradient."""
    def __init__(self, state, goal, previous, config):
        self.state = np.array(state, dtype=float, copy=True)
        self.goal = np.array(goal, dtype=float, copy=True)
        self.previous = np.array(previous, dtype=float, copy=True)
        self.config = config
        self._x = None
        self._value = None

    def evaluate(self, flat):
        flat = np.asarray(flat, dtype=float)
        if self._x is not None and np.array_equal(flat, self._x):
            return self._value
        cfg = self.config
        n, dt = cfg.model['horizon'], cfg.model['dt']
        controls = flat.reshape(n, 2)
        h = step_schedule(cfg.model)
        states = rollout(self.state, controls, h)
        sensitivity = np.zeros((n + 1, 4, 2 * n))
        for k, dt in enumerate(h):
            psi, speed = states[k, 2:]
            f = np.eye(4)
            f[0, 2], f[0, 3] = -speed * np.sin(psi) * dt, np.cos(psi) * dt
            f[1, 2], f[1, 3] = speed * np.cos(psi) * dt, np.sin(psi) * dt
            sensitivity[k + 1] = f @ sensitivity[k]
            sensitivity[k + 1, 2, 2 * k + 1] += dt
            sensitivity[k + 1, 3, 2 * k] += dt
        state_gradient = 2 * cfg.cost['goal_weight'] * (states[1:, :2] - self.goal)
        gradient = np.einsum('ni,nij->j', state_gradient, sensitivity[1:, :2])
        changes = np.diff(np.vstack((self.previous, controls)), axis=0)
        effort = 2 * controls * np.asarray(cfg.cost['control_diagonal'])
        smooth = 2 * changes * np.asarray(cfg.cost['change_diagonal'])
        effort += smooth
        effort[:-1] -= smooth[1:]
        gradient += effort.ravel()
        value = goal_cost(states, self.goal, cfg.cost['goal_weight']) + control_cost(
            controls, self.previous, cfg.cost['control_diagonal'], cfg.cost['change_diagonal'])
        self._x = flat.copy()
        self._value = (value, gradient, states)
        return self._value

    def fun(self, x):
        return self.evaluate(x)[0]

    def jac(self, x):
        return self.evaluate(x)[1].copy()


@dataclass
class AnalyticMPCResult(MPCResult):
    nfev: int = 0
    njev: int = 0


class AnalyticMPCSolver(MPCSolver):
    """Same initialization, constraints, acceptance, repair and fallback as Stage 1."""
    def solve(self, robot_state, goal, previous_control, *, allow_negative_initial=False):
        cfg = self.config
        state, goal, previous = (np.asarray(x, dtype=float) for x in (robot_state, goal, previous_control))
        if state.shape != (4,) or goal.shape != (2,) or previous.shape != (2,):
            raise ValueError('expected state (4,), goal (2,), previous control (2,)')
        if not all(np.isfinite(x).all() for x in (state, goal, previous)):
            raise ValueError('nonfinite MPC input')
        speed_min, speed_max = cfg.limits['speed']
        if state[3] > speed_max or (state[3] < speed_min and not allow_negative_initial):
            raise ValueError('initial speed outside bounds')
        if state[3] < speed_min and state[3] + cfg.model['dt'] * cfg.limits['acceleration'][1] < speed_min - 1e-12:
            raise ValueError('initial speed cannot reach future speed bound within one step')
        # The linear constraints already apply to x[1:] only. The measured x[0]
        # is fixed, so check the future states separately only in this opt-in mode.
        future_only = allow_negative_initial and state[3] < speed_min
        def violation_of(states, controls):
            return constraint_violation(states[1:] if future_only else states, controls, cfg)
        seed, warm_started = self._initial_guess(state, goal)
        seed_value = objective(seed.ravel(), state, goal, previous, cfg)
        problem = Stage1Evaluation(state, goal, previous, cfg)
        start = perf_counter()
        nfev = njev = 0
        try:
            raw = minimize(problem.fun, seed.ravel(), jac=problem.jac, method='SLSQP',
                           bounds=input_bounds(cfg), constraints=[velocity_constraint(state, cfg)],
                           options={'maxiter': cfg.solver['max_iterations'], 'ftol': cfg.solver['ftol']})
            candidate = np.asarray(raw.x).reshape(cfg.model['horizon'], 2)
            violation = violation_of(rollout(state, candidate, step_schedule(cfg.model)), candidate)
            accepted = bool(raw.success and np.isfinite(raw.fun) and
                            violation <= cfg.solver['constraint_tolerance'])
            status, message, success, iterations = int(raw.status), str(raw.message), bool(raw.success), int(raw.nit)
            nfev, njev = int(raw.nfev), int(raw.njev)
        except (ValueError, FloatingPointError, RuntimeError) as exc:
            accepted, success, status, message, iterations = False, False, -1, str(exc), 0
            violation = float('inf')
        solve_seconds = perf_counter() - start
        if accepted:
            controls = project_controls(candidate, state[3], cfg)
            self._last_controls = controls.copy()
        else:
            braking = np.zeros((cfg.model['horizon'], 2))
            braking[:, 0] = cfg.limits['acceleration'][0]
            controls = project_controls(braking, state[3], cfg)
            self._last_controls = None
        predicted = rollout(state, controls, step_schedule(cfg.model))
        jg = goal_cost(predicted, goal, cfg.cost['goal_weight'])
        jc = control_cost(controls, previous, cfg.cost['control_diagonal'], cfg.cost['change_diagonal'])
        return AnalyticMPCResult(controls, predicted, accepted, success, status, message, jg + jc, jg, jc,
                                 solve_seconds, iterations, violation, violation_of(predicted, controls),
                                 warm_started, seed_value, self._cold_restart, nfev, njev)
