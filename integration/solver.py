"""Stage 4 single-shooting SLSQP with SRM and nonnegative safety slack."""
from dataclasses import dataclass
from time import perf_counter
import numpy as np
from scipy.optimize import minimize, Bounds, LinearConstraint
from mpc.mpc_solver import MPCSolver
from mpc.constraints import input_bounds, velocity_constraint, project_controls, constraint_violation
from mpc.robot_dynamics import rollout
from risk.monte_carlo import prepare_risk_context
from .evaluation import CycleProblem


@dataclass
class IntegratedResult:
    controls: np.ndarray
    states: np.ndarray
    slack: np.ndarray
    context: object
    components: dict
    accepted: bool
    solver_success: bool
    status: int
    message: str
    fallback_reason: str
    solve_seconds: float
    iterations: int
    evaluations: int
    warm_started: bool
    cold_restart: bool
    raw_violation: float
    violation: float
    seed_risk: float


class IntegratedSolver:
    def __init__(self, config):
        self.config = config
        self.seed_solver = MPCSolver(config["base"])
        self.last_slack = None
        self.context_preparations = 0

    def prepare_context(self, predictions, rng):
        if not predictions:
            return None
        self.context_preparations += 1
        return prepare_risk_context(predictions, self.config["model"]["sample_count"], rng,
                                    **{key: self.config["risk"][key] for key in ("theta_min", "theta_max", "sigma_ref")})

    def solve(self, robot_state, goal, previous_control, predictions, rng, *, allow_negative_initial=False,
              allow_above_limit_initial=False):
        state, goal, previous = (np.array(value, dtype=float, copy=True) for value in (robot_state, goal, previous_control))
        base, cfg = self.config["base"], self.config
        if state.shape != (4,) or goal.shape != (2,) or previous.shape != (2,) or not all(np.isfinite(x).all() for x in (state, goal, previous)):
            raise ValueError("invalid integrated solver input")
        speed_min, speed_max = base.limits["speed"]
        if ((state[3] > speed_max and not allow_above_limit_initial) or
                (state[3] < speed_min and not allow_negative_initial)):
            raise ValueError("invalid initial speed")
        if state[3] < speed_min and state[3] + base.model['dt'] * base.limits['acceleration'][1] < speed_min - 1e-12:
            raise ValueError('initial speed cannot reach future speed bound within one step')
        if state[3] > speed_max and state[3] + base.model['dt'] * base.limits['acceleration'][0] > speed_max + 1e-12:
            raise ValueError('initial speed cannot reach future speed bound within one step')
        future_only = ((allow_negative_initial and state[3] < speed_min) or
                       (allow_above_limit_initial and state[3] > speed_max))
        start = perf_counter()
        context = self.prepare_context(predictions, rng)  # exactly once per control cycle
        problem = CycleProblem(state, goal, previous, context, cfg)
        n, ns = problem.n, problem.no*problem.n
        seed, warm = self.seed_solver._initial_guess(state, goal)
        seed_states = rollout(state, seed, base.model["dt"])
        # Opt-in for offline evaluation. The production configuration does
        # not enable this until the complete asynchronous path is validated.
        if not warm and problem.no and cfg['solver'].get('directional_seed', False):
            distance = np.linalg.norm(seed_states[None, 1:, :2]-context.mean_states[..., :2], axis=-1)
            risk_distance = cfg['loss']['robot_radius'] + cfg['loss']['obstacle_radius'] + cfg['loss']['d_safe']
            if np.any(distance < np.maximum(problem.clearance, risk_distance)):
                seed[:min(10, n), 1] = np.clip(.5, *base.limits['yaw_rate'])
                seed_states = rollout(state, seed, base.model['dt'])
        seed_slack = np.zeros((problem.no, n))
        if problem.no:
            depth = problem.clearance-np.linalg.norm(seed_states[None, 1:, :2]-context.mean_states[..., :2], axis=-1)
            seed_slack = np.maximum(depth, 0)
            if warm and self.last_slack is not None and self.last_slack.shape == seed_slack.shape:
                seed_slack = np.maximum(seed_slack, np.column_stack([self.last_slack[:, 1:], self.last_slack[:, -1]]))
        x0 = np.r_[seed.ravel(), seed_slack.ravel()]
        seed_value = problem.evaluate(x0)
        seed_risk = seed_value["risk_cost"]
        bounds = input_bounds(base)
        bounds = Bounds(np.r_[bounds.lb, np.zeros(ns)], np.r_[bounds.ub, np.full(ns, np.inf)])
        velocity = velocity_constraint(state, base)
        linear = LinearConstraint(np.column_stack([velocity.A, np.zeros((n, ns))]), velocity.lb, velocity.ub)
        constraints = [linear]
        if ns:
            constraints.append({"type": "ineq", "fun": lambda x: problem.evaluate(x)["constraint"],
                                "jac": lambda x: problem.evaluate(x)["constraint_jac"]})
        success, accepted, status, message, iterations, raw_violation = False, False, -1, "", 0, float("inf")
        reason = "solver_failure"
        try:
            raw = minimize(lambda x: problem.evaluate(x)["objective"], x0, method="SLSQP",
                           jac=lambda x: problem.evaluate(x)["gradient"], bounds=bounds, constraints=constraints,
                           options={"maxiter": cfg["solver"]["max_iterations"], "ftol": cfg["solver"]["ftol"]})
            success, status, message, iterations = bool(raw.success), int(raw.status), str(raw.message), int(raw.nit)
            if np.isfinite(raw.x).all() and np.isfinite(raw.fun):
                raw_value = problem.evaluate(raw.x)
                raw_violation = self._violation(raw_value, base, future_only)
                status8_candidate = (cfg['solver'].get('accept_status8', False) and status == 8 and
                                     not success and np.isfinite(raw_value['objective']) and
                                     raw_value['objective'] <= seed_value['objective'])
                accepted = ((success or status8_candidate) and
                            raw_violation <= cfg["solver"]["constraint_tolerance"])
                if accepted:
                    controls = project_controls(raw_value["controls"], state[3], base)
                    repaired_states = rollout(state, controls, base.model["dt"])
                    slack = np.maximum(raw_value["slack"], 0)
                    if ns:
                        slack = np.maximum(slack, problem.clearance-np.linalg.norm(repaired_states[None, 1:, :2]-context.mean_states[..., :2], axis=-1))
                    value = problem.evaluate(np.r_[controls.ravel(), slack.ravel()])
                    if status8_candidate and (value['objective'] > seed_value['objective'] or
                            self._violation(value, base, future_only) > cfg['solver']['constraint_tolerance']):
                        accepted, reason = False, 'status8_repair_guard'
                    elif ns and np.max(slack[:, 0]) > cfg["safety"]["first_step_slack_limit"]:
                        accepted, reason = False, "first_step_slack_guard"
                    elif ns and np.min(np.linalg.norm(repaired_states[1, :2]-context.mean_states[:, 0, :2], axis=-1)
                                       -cfg["loss"]["robot_radius"]-cfg["loss"]["obstacle_radius"]) < cfg["safety"]["first_step_min_surface_gap"]:
                        accepted, reason = False, "first_step_mean_gap_guard"
            else:
                reason = "nonfinite_solution"
        except (ValueError, FloatingPointError, RuntimeError, np.linalg.LinAlgError) as exc:
            message = f"{type(exc).__name__}: {exc}"
        if accepted:
            reason = ""
            self.seed_solver._last_controls = controls.copy()
            self.last_slack = slack.copy()
        else:
            braking = np.zeros((n, 2))
            braking[:, 0] = base.limits["acceleration"][0]
            controls = project_controls(braking, state[3], base)
            states = rollout(state, controls, base.model["dt"])
            slack = np.maximum(problem.clearance-np.linalg.norm(states[None, 1:, :2]-context.mean_states[..., :2], axis=-1), 0) if ns else np.empty((0, n))
            value = problem.evaluate(np.r_[controls.ravel(), slack.ravel()])
            self.seed_solver._last_controls, self.last_slack = None, None
        elapsed = perf_counter()-start
        return IntegratedResult(controls.copy(), value["states"].copy(), slack.copy(), context, value,
                                bool(accepted), success, status, message, reason, elapsed, iterations,
                                problem.evaluations, warm, self.seed_solver._cold_restart, raw_violation,
                                self._violation(value, base, future_only), seed_risk)

    @staticmethod
    def _violation(value, base, future_only=False):
        physical = constraint_violation(value["states"][1:] if future_only else value["states"], value["controls"], base)
        slack = max(0., float(-value["slack"].min())) if value["slack"].size else 0.
        geometry = max(0., float(-value["constraint"].min())) if value["constraint"].size else 0.
        return max(physical, slack, geometry)
