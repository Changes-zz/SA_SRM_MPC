"""SLSQP single-shooting MPC, warm start and explicit failure fallback."""
from dataclasses import dataclass
from time import perf_counter

import numpy as np
from scipy.optimize import minimize

from .constraints import input_bounds, velocity_constraint, constraint_violation, project_controls
from .mpc_objective import objective, goal_cost, control_cost
from .robot_dynamics import rollout, step, step_schedule, shift_indices, shift_warm_start


@dataclass
class MPCResult:
    controls: np.ndarray
    predicted_states: np.ndarray
    accepted: bool
    solver_success: bool
    status: int
    message: str
    objective: float
    goal_cost: float
    control_cost: float
    solve_seconds: float
    iterations: int
    raw_constraint_violation: float
    constraint_violation: float
    warm_started: bool
    seed_objective: float
    cold_restart: bool


class MPCSolver:
    def __init__(self, config):
        self.config = config
        self._last_controls = None
        self._cold_restart = False

    def _initial_guess(self, state, goal):
        cfg = self.config
        self._cold_restart = bool(
            self._last_controls is not None
            and state[3] < cfg.simulation["speed_tolerance"]
            and abs(self._last_controls[0, 0]) < cfg.solver["restart_acceleration_threshold"]
            and np.linalg.norm(goal - state[:2]) > cfg.simulation["position_tolerance"])
        if self._cold_restart:
            # A shifted stationary plan can remain a local minimum. Retry the
            # geometric seed while retaining the exact same objective.
            self._last_controls = None
        if self._last_controls is not None:
            shifted = shift_warm_start(self._last_controls, cfg.model)
            return project_controls(shifted, state[3], cfg), True
        # A deterministic feasible turn-then-move seed breaks the exact opposite
        # heading stationary point. It changes only initialization, not the cost.
        s = state.copy()
        seed = []
        for dt in step_schedule(cfg.model):
            delta = goal - s[:2]
            error = np.arctan2(np.sin(np.arctan2(delta[1], delta[0]) - s[2]),
                               np.cos(np.arctan2(delta[1], delta[0]) - s[2]))
            omega = np.clip(error / dt, *cfg.limits["yaw_rate"])
            desired_v = (min(cfg.limits["speed"][1],
                             np.sqrt(2 * abs(cfg.limits["acceleration"][0]) * np.linalg.norm(delta)))
                         if abs(error) <= cfg.solver["seed_heading_tolerance"] else 0.)
            candidate = [[(desired_v - s[3]) / dt, omega]]
            u = project_controls(candidate, s[3], cfg, [dt])[0]
            seed.append(u)
            s = step(s, u, dt)
        return np.asarray(seed), False

    def solve(self, robot_state, goal, previous_control):
        cfg = self.config
        state, goal, previous = (np.asarray(x, dtype=float) for x in (robot_state, goal, previous_control))
        if state.shape != (4,) or goal.shape != (2,) or previous.shape != (2,):
            raise ValueError("expected state (4,), goal (2,), previous control (2,)")
        if not all(np.isfinite(x).all() for x in (state, goal, previous)):
            raise ValueError("nonfinite MPC input")
        if not cfg.limits["speed"][0] <= state[3] <= cfg.limits["speed"][1]:
            raise ValueError("initial speed outside bounds")
        seed, warm_started = self._initial_guess(state, goal)
        args = (state, goal, previous, cfg)
        seed_value = objective(seed.ravel(), *args)
        start = perf_counter()
        try:
            raw = minimize(objective, seed.ravel(), args=args, method="SLSQP",
                           bounds=input_bounds(cfg), constraints=[velocity_constraint(state, cfg)],
                           options={"maxiter": cfg.solver["max_iterations"], "ftol": cfg.solver["ftol"]})
            candidate = np.asarray(raw.x).reshape(cfg.model["horizon"], 2)
            violation = constraint_violation(rollout(state, candidate, step_schedule(cfg.model)), candidate, cfg)
            accepted = bool(raw.success and np.isfinite(raw.fun) and
                            violation <= cfg.solver["constraint_tolerance"])
            status, message, success, iterations = int(raw.status), str(raw.message), bool(raw.success), int(raw.nit)
        except (ValueError, FloatingPointError, RuntimeError) as exc:
            accepted, success, status, message, iterations = False, False, -1, str(exc), 0
            violation = float("inf")
        solve_seconds = perf_counter() - start
        if accepted:
            # Repair <= tolerance numerical residuals before physical execution.
            controls = project_controls(candidate, state[3], cfg)
            self._last_controls = controls.copy()
        else:
            # Forward-only robot: feasible maximum braking, zero yaw rate.
            braking = np.zeros((cfg.model["horizon"], 2))
            braking[:, 0] = cfg.limits["acceleration"][0]
            controls = project_controls(braking, state[3], cfg)
            self._last_controls = None
        predicted = rollout(state, controls, step_schedule(cfg.model))
        jg = goal_cost(predicted, goal, cfg.cost["goal_weight"])
        jc = control_cost(controls, previous, cfg.cost["control_diagonal"], cfg.cost["change_diagonal"])
        return MPCResult(controls, predicted, accepted, success, status, message, jg + jc, jg, jc,
                         solve_seconds, iterations, violation, constraint_violation(predicted, controls, cfg),
                         warm_started, seed_value, self._cold_restart)
