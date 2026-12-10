"""Stage 4 single-shooting SLSQP with SRM and nonnegative safety slack."""
from dataclasses import dataclass
from time import perf_counter
from types import SimpleNamespace
import numpy as np
from scipy.optimize import minimize, Bounds, LinearConstraint
from mpc.mpc_solver import MPCSolver
from mpc.constraints import input_bounds, velocity_constraint, project_controls, constraint_violation
from mpc.robot_dynamics import rollout, step, step_schedule, shift_indices, shift_warm_start
from risk.monte_carlo import prepare_risk_context
from .evaluation import CycleProblem, static_segment_clearance


from .solver import StaticSolveBudgetExceeded


def _uniform_dynamic_escape_floors(first_gaps, nominal_gaps, hard_gap, horizon, dt=.1):
    """Cover every immutable-step nominal-margin intrusion above the hard floor.

    Recover the full nominal reserve after a short escape window; the physical
    floor and the independent escape-vs-braking check remain mandatory.
    """
    first_gaps, nominal_gaps = np.asarray(first_gaps), np.asarray(nominal_gaps)
    escaping = (first_gaps >= hard_gap) & (first_gaps < nominal_gaps)
    floors = np.repeat(nominal_gaps[:, None], horizon, axis=1)
    # Reserve recovery is distinct from the MPC prediction horizon. Forcing
    # the full reserve at 2 s can exceed even an unconstrained reachability
    # bound; a feasible physical escape must not be rejected for that alone.
    hold = min(5, horizon)
    recover = max(hold+1, int(np.ceil(4./dt)))
    floors[escaping, :hold] = hard_gap
    stop = min(recover, horizon)
    if stop > hold:
        fraction = np.arange(1, stop-hold+1)/(recover-hold)
        floors[escaping, hold:stop] = hard_gap+(nominal_gaps[escaping, None]-hard_gap)*fraction
    return floors, escaping


def dynamic_escape_floors(first_gaps, nominal_gaps, hard_gap, horizon, dt=.1):
    h = np.full(horizon, float(dt)) if np.ndim(dt) == 0 else np.asarray(dt, dtype=float)
    if h.shape != (horizon,) or not np.isfinite(h).all() or np.any(h <= 0):
        raise ValueError('invalid recovery time grid')
    if np.all(h == h[0]):
        return _uniform_dynamic_escape_floors(first_gaps, nominal_gaps, hard_gap, horizon, float(h[0]))
    first, nominal = np.asarray(first_gaps), np.asarray(nominal_gaps)
    escaping = (first >= hard_gap) & (first < nominal)
    floors = np.repeat(nominal[:,None], horizon, axis=1)
    fraction = np.clip((np.cumsum(h)-.5)/3.5, 0., 1.)
    floors[escaping] = hard_gap+(nominal[escaping,None]-hard_gap)*fraction
    return floors, escaping


def terminal_alignment_seed(state, goal, base):
    """Forward-only brake, align at rest, then approach slowly and stop.

    This is an optimisation initial guess, never a separate execution policy.
    The caller must compare the full objective and validate the complete scene.
    """
    state = np.array(state, dtype=float, copy=True)
    dt, n = base.model['dt'], base.model['horizon']
    h = step_schedule(base.model)
    controls = np.zeros((n, 2))
    position_tol = base.simulation['position_tolerance']
    stopped, aligned = abs(state[3]) < 1e-8, False
    for k, dt in enumerate(h):
        vector = goal-state[:2]
        distance = float(np.linalg.norm(vector))
        error = np.arctan2(np.sin(np.arctan2(vector[1], vector[0])-state[2]),
                           np.cos(np.arctan2(vector[1], vector[0])-state[2]))
        if not stopped:
            u = [base.limits['acceleration'][0], 0.]
        elif not aligned and abs(error) > .02:
            u = [0., error/dt]
        else:
            aligned = True
            desired = min(base.limits['speed'][1], .15, max(0., (distance-.5*position_tol)/.6))
            u = [(desired-state[3])/dt, 0.]
        controls[k] = project_controls([u], state[3], base, [dt])[0]
        state = step(state, controls[k], dt)
        stopped = stopped or abs(state[3]) < 1e-8
    return controls


def escape_better_than_braking(states, braking_states, context, clearance, radius, gap, dt, steps=3):
    """Compare modeled escape to braking without weakening the physical gap.

    This is a mean-prediction check, not a tracking-error or collision guarantee.
    """
    means = context.mean_states[:, :, :2]
    d = np.linalg.norm(states[None, 1:, :2] - means, axis=-1)
    b = np.linalg.norm(braking_states[None, 1:, :2] - means, axis=-1)
    if d.shape[1] < 5:
        return False
    # Check continuous relative-motion segments for the executable prefix.
    # Mean at time zero follows from the first CV prediction.
    first = means[:, 0] - context.mean_states[:, 0, 2:4] * dt
    obstacle_path = np.concatenate((first[:, None, :], means), axis=1)
    r0 = states[None, :steps, :2] - obstacle_path[:, :steps, :]
    r1 = states[None, 1:steps+1, :2] - obstacle_path[:, 1:steps+1, :]
    delta = r1-r0
    den = np.sum(delta*delta, axis=-1)
    fraction = np.clip(np.divide(-np.sum(r0*delta, axis=-1), den,
                                out=np.zeros_like(den), where=den > 0), 0., 1.)
    closest = np.linalg.norm(r0 + fraction[..., None]*delta, axis=-1)
    if np.any(closest < np.asarray(radius).reshape(-1, 1) + gap):
        return False
    # Do not improve one obstacle by worsening another. Require a tangible
    # improvement in the largest predicted violation at steps 2-5.
    debt = np.maximum(clearance[:, 1:5]-d[:, 1:5], 0.)
    baseline = np.maximum(clearance[:, 1:5]-b[:, 1:5], 0.)
    return bool(np.all(np.max(debt, axis=1) <= np.max(baseline, axis=1) + 1e-6) and
                np.all(debt <= baseline + .005) and
                np.max(debt) + .005 <= np.max(baseline))


def static_plan_violation(clearance, d_min, far_gap, plan_steps=3):
    """Executable segments retain d_min; later ones retain geometric gap."""
    clearance = np.asarray(clearance, dtype=float)
    if not clearance.size:
        return 0.
    near = max(0., float(-clearance[:, :plan_steps].min()))
    far = (max(0., float(-clearance[:, plan_steps:].min()) - d_min + far_gap)
           if clearance.shape[1] > plan_steps else 0.)
    return max(near, far)


def static_escape_violation(states, obstacles, robot_radius, d_min, hard_gap, plan_steps=3):
    """Check continuous clearance and non-worsening escape from a soft-margin intrusion."""
    obstacles = np.asarray(obstacles, dtype=float).reshape(-1, 3)
    states = np.asarray(states, dtype=float)
    clearance = static_segment_clearance(states, obstacles, robot_radius, d_min)
    if not clearance.size:
        return 0.
    c0 = np.linalg.norm(states[0, :2]-obstacles[:, :2], axis=1)-robot_radius-obstacles[:, 2]-d_min
    endpoint = np.linalg.norm(states[min(plan_steps, len(states)-1), :2]-obstacles[:, :2], axis=1)-robot_radius-obstacles[:, 2]-d_min
    allowed = np.where(c0 >= 0., 0., np.maximum(c0-.002, hard_gap-d_min))
    violations = [float(np.max(allowed[:, None]-clearance[:, :plan_steps])),
                  float(np.max(hard_gap-d_min-c0))]
    escaping = c0 < 0.
    if np.any(escaping):
        # A forward-only robot may first need to rotate in place.  Permit
        # rotation only when it measurably points away from each nearby circle.
        vec = states[0, :2]-obstacles[:, :2]
        norms = np.linalg.norm(vec, axis=1)
        away = vec / np.maximum(norms[:, None], 1e-12)
        angle0 = states[0, 2]
        angle1 = states[min(plan_steps, len(states)-1), 2]
        improvement = away @ (np.array([np.cos(angle1), np.sin(angle1)])-
                              np.array([np.cos(angle0), np.sin(angle0)]))
        facing = away @ np.array([np.cos(angle0), np.sin(angle0)]) < 0.
        turn_deficit = np.where(facing, .05-improvement, np.inf)
        distance_deficit = c0+1e-5-endpoint
        violations.append(float(np.max(np.minimum(distance_deficit[escaping], turn_deficit[escaping]))))
        knots = np.linalg.norm(states[None, :min(plan_steps+1, len(states)), :2]-obstacles[:, None, :2], axis=2)
        if knots.shape[1] > 1:
            violations.append(float(np.max(-np.diff(knots[escaping], axis=1)-.002)))
    if clearance.shape[1] > plan_steps:
        violations.append(float(np.max(-clearance[:, plan_steps:]-d_min+hard_gap)))
    return max(0., *violations)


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
    homotopy: dict


STATUS8_RETRY_MESSAGE = 'status8_scaled_retry; '


def objective_scaling(seed_value, options, solve_ftol, *, retry=False):
    """Constant positive numerical scaling; physical costs and guards keep their units."""
    mode = options.get('objective_scale_mode', 'none')
    if mode == 'status8_retry':
        if not retry:
            return 1., solve_ftol
        if 'objective_scale_value' in options:
            scale = float(options['objective_scale_value'])
            if not np.isfinite(scale) or scale <= 0:
                raise ValueError('objective_scale_value must be finite and positive')
        else:
            target = float(options.get('objective_scale_target', 100.))
            if not np.isfinite(target) or target <= 0:
                raise ValueError('objective_scale_target must be finite and positive')
            magnitude = max(abs(seed_value['objective']), float(np.linalg.norm(seed_value['gradient'])))
            scale = max(1., min(1e6, magnitude / target))
        return scale, solve_ftol
    if mode == 'none':
        return 1., solve_ftol
    if mode == 'fixed':
        scale = float(options.get('objective_scale_value', 1000.))
        if not np.isfinite(scale) or scale <= 0:
            raise ValueError('objective_scale_value must be finite and positive')
        return scale, solve_ftol / scale
    if mode == 'auto':
        target = float(options.get('objective_scale_target', 100.))
        if not np.isfinite(target) or target <= 0:
            raise ValueError('objective_scale_target must be finite and positive')
        scale = max(1., min(1e6, max(abs(seed_value['objective']),
                    float(np.linalg.norm(seed_value['gradient']))) / target))
        return scale, max(1e-11, solve_ftol / scale)
    raise ValueError('invalid objective_scale_mode')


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
                                    fixed_theta=self.config['risk'].get('fixed_theta'),
                                    **{key: self.config["risk"][key] for key in ("theta_min", "theta_max", "sigma_ref")})

    def solve(self, robot_state, goal, previous_control, predictions, rng, *, allow_negative_initial=False,
              allow_above_limit_initial=False, static_obstacles=(), online_budget=None, obstacle_radii=None,
              static_escape=False):
        state, goal, previous = (np.array(value, dtype=float, copy=True) for value in (robot_state, goal, previous_control))
        base, cfg = self.config["base"], self.config
        h = step_schedule(base.model)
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
        all_static = np.asarray(static_obstacles, dtype=float)
        if all_static.size == 0:
            all_static = np.empty((0, 3))
        if (all_static.ndim != 2 or all_static.shape[1] != 3 or
                not np.isfinite(all_static).all() or np.any(all_static[:, 2] <= 0)):
            raise ValueError('static obstacles must be finite (x, y, positive radius) rows')
        has_static = bool(len(all_static))
        active_static = all_static
        if has_static:
            dt_h, n_h = base.model["dt"], base.model["horizon"]
            v_upper = np.minimum(speed_max, np.maximum(0., state[3]) + np.r_[0., np.cumsum(h[:-1])] * base.limits["acceleration"][1])
            v_upper[0] = abs(state[3])
            max_reach = float(np.sum(v_upper*h))
            static_margin = cfg["safety"]["d_min"] + cfg["safety"].get("static_knot_margin", .005)
            surface_all = np.linalg.norm(all_static[:, :2] - state[:2], axis=1) - cfg["loss"]["robot_radius"] - all_static[:, 2]
            active_static = all_static[surface_all - static_margin <= max_reach + 1e-6]
        problem = CycleProblem(state, goal, previous, context, cfg, static_obstacles=all_static if static_escape else active_static,
                               obstacle_radii=obstacle_radii, condense_static=static_escape,
                               condense_dynamic=static_escape)
        n, nd = problem.n, problem.no*problem.n
        ns = problem.ndynamic_variables + problem.nstatic_variables
        seed, warm = self.seed_solver._initial_guess(state, goal)
        seed_states = rollout(state, seed, h)
        static_seed_priority = False
        if static_escape and problem.nstatic:
            surface = np.linalg.norm(state[:2]-problem.static_obstacles[:, :2], axis=1)-cfg['loss']['robot_radius']-problem.static_obstacles[:, 2]
            seed_gap = static_segment_clearance(seed_states, problem.static_obstacles, cfg['loss']['robot_radius'], 0.)
            nearby = np.min(surface) < cfg['safety']['d_min'] + .15
            if (nearby and (not warm or np.min(surface) < cfg['safety']['d_min']+.001)) or (seed_gap.size and np.min(seed_gap) < cfg['safety']['first_step_min_surface_gap']):
                nearest = problem.static_obstacles[int(np.argmin(surface)), :2]
                away_angle = np.arctan2(state[1]-nearest[1], state[0]-nearest[0])
                diff = np.arctan2(np.sin(away_angle-state[2]), np.cos(away_angle-state[2]))
                count = min(8, n)
                seed[:count, 0] = base.limits['acceleration'][0]
                seed[:count, 1] = base.limits['yaw_rate'][1] if diff >= 0 else base.limits['yaw_rate'][0]
                seed = project_controls(seed, state[3], base)
                seed_states = rollout(state, seed, h)
                static_seed_priority = True
        if static_escape and not static_seed_priority:
            goal_vector = goal-state[:2]
            goal_distance = float(np.linalg.norm(goal_vector))
            goal_diff = np.arctan2(np.sin(np.arctan2(goal_vector[1], goal_vector[0])-state[2]),
                                   np.cos(np.arctan2(goal_vector[1], goal_vector[0])-state[2]))
            progress = goal_distance-float(np.linalg.norm(goal-seed_states[-1, :2]))
            if goal_distance >= .6 and state[3] < .05 and abs(goal_diff) > np.pi/3 and progress < .02:
                dt = base.model['dt']
                yaw = base.limits['yaw_rate'][1] if goal_diff > 0 else base.limits['yaw_rate'][0]
                turn_steps = min(n, int(np.ceil(abs(goal_diff)/(abs(yaw)*dt))))
                if not np.all(h == h[0]):
                    turn_steps = min(n, int(np.searchsorted(np.cumsum(h), abs(goal_diff)/abs(yaw), side='left'))+1)
                seed = np.zeros((n, 2))
                seed[:turn_steps, 0] = base.limits['acceleration'][0]
                seed[:turn_steps, 1] = yaw
                if turn_steps < n:
                    seed[turn_steps-1, 1] = ((goal_diff - yaw*dt*(turn_steps-1))/dt if np.all(h == h[0]) else
                        (goal_diff-yaw*np.sum(h[:turn_steps-1]))/h[turn_steps-1])
                    seed[turn_steps:, 0] = base.limits['acceleration'][1]
                seed = project_controls(seed, state[3], base)
                seed_states = rollout(state, seed, h)
        # Opt-in for offline evaluation. The production configuration does
        # not enable this until the complete asynchronous path is validated.
        if not warm and problem.no and cfg['solver'].get('directional_seed', False):
            distance = np.linalg.norm(seed_states[None, 1:, :2]-context.mean_states[..., :2], axis=-1)
            risk_distance = cfg['loss']['robot_radius'] + problem.obstacle_radii[:, None] + cfg['loss']['d_safe']
            if np.any(distance < np.maximum(problem.clearance, risk_distance)):
                seed[:min(10, n), 1] = np.clip(.5, *base.limits['yaw_rate'])
                seed_states = rollout(state, seed, h)
        dynamic_upper = np.full((problem.no, n), np.inf)
        dyn_escaping_any = False
        if static_escape and problem.no:
            # Keep the configured nominal clearance throughout the
            # prediction horizon. Safety slack may soften chance margins,
            # but must not make a future nominal collision feasible.
            # Reserve the possible relative travel over the three executable
            # control steps. A zero-speed fallback cannot undo entering a
            # crossing path while a new asynchronous plan is in flight.
            hold = float(np.sum(h[:min(3,n)]))
            relative_speed = base.limits['speed'][1]+np.linalg.norm(context.mean_states[:, 0, 2:], axis=1)
            nominal_gap = max(cfg['safety']['d_min'],cfg['safety']['first_step_min_surface_gap'])+hold*relative_speed
            problem.clearance = np.maximum(problem.clearance,cfg['loss']['robot_radius']+
                problem.obstacle_radii[:, None]+nominal_gap[:, None])
            dynamic_upper = np.maximum(problem.clearance-cfg['loss']['robot_radius']-
                problem.obstacle_radii[:, None]-nominal_gap[:, None], 0.)
            # Step 1 is immutable under explicit Euler. Every intrusion into
            # the nominal reserve must activate escape, not just d_min+dt*vrel.
            hard_gap = cfg['safety']['first_step_min_surface_gap']
            pos1 = state[:2] + state[3] * np.array([np.cos(state[2]), np.sin(state[2])]) * base.model['dt']
            dyn_gap1 = np.linalg.norm(pos1 - context.mean_states[:, 0, :2], axis=1) - cfg['loss']['robot_radius'] - problem.obstacle_radii
            floors, dyn_escaping = dynamic_escape_floors(dyn_gap1, nominal_gap, hard_gap, n, h)
            dyn_escaping_any = bool(np.any(dyn_escaping))
            if dyn_escaping_any:
                for j in np.flatnonzero(dyn_escaping):
                    escape_cap = np.maximum(problem.clearance[j] - cfg['loss']['robot_radius'] - problem.obstacle_radii[j] - floors[j], 0.)
                    dynamic_upper[j] = np.maximum(dynamic_upper[j], escape_cap)
        seed_slack = np.zeros((problem.no, n))
        if problem.no:
            depth = problem.clearance-np.linalg.norm(seed_states[None, 1:, :2]-context.mean_states[..., :2], axis=-1)
            seed_slack = np.maximum(depth, 0)
            if warm and self.last_slack is not None and self.last_slack.shape == seed_slack.shape:
                seed_slack = np.maximum(seed_slack, shift_warm_start(self.last_slack.T, base.model).T)
        static_depth = (cfg['loss']['robot_radius'] + problem.static_obstacles[:, None, 2] + cfg['safety']['d_min'] + cfg['safety'].get('static_knot_margin', .005) -
                        np.linalg.norm(seed_states[None, 1:, :2]-problem.static_obstacles[:, None, :2], axis=-1))
        static_seed_slack = np.maximum(static_depth, 0.)
        bounds = input_bounds(base)
        static_upper = np.full((problem.nstatic, n), np.inf)
        if problem.nstatic:
            # Keep executable knot slack inside the extra geometric margin;
            # the independent segment guard still validates the whole arc.
            static_upper[:, :3] = max(0., cfg['safety'].get('static_knot_margin', .005) - .001)
            if static_escape:
                surface = np.linalg.norm(state[:2]-problem.static_obstacles[:, :2], axis=1)-cfg['loss']['robot_radius']-problem.static_obstacles[:, 2]
                depth0 = np.maximum(0., cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin', .005)-surface)
                eligible = (surface >= cfg['safety']['first_step_min_surface_gap']) & (depth0 > static_upper[:, 0])
                step_allow = .002 + max(0., state[3])*base.model['dt']
                hard_slack_cap = cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin', .005)-cfg['safety']['first_step_min_surface_gap']
                static_upper[eligible, :3] = np.maximum(static_upper[eligible, :3],
                    np.minimum(depth0[eligible, None]+step_allow, hard_slack_cap))
        if static_escape:
            static_seed_slack = np.minimum(static_seed_slack, static_upper)
        seed_slack = np.minimum(seed_slack, dynamic_upper)
        if problem.condense_static:
            problem.configure_static_floor(static_upper, cfg['safety']['first_step_min_surface_gap'], no_worsening=True)
        if problem.condense_dynamic:
            problem.configure_dynamic_floor(dynamic_upper)
        x0 = problem.pack(seed, seed_slack, static_seed_slack)
        seed_value = problem.evaluate(x0)
        if static_escape and problem.no and not static_seed_priority:
            # A stopped warm plan (or infeasible nominal seed) can remain in a
            # crossing target's future path. Compare a small set of turning /
            # accelerating / braking seeds using the same risk samples, without
            # changing execution guards.
            distance = np.linalg.norm(seed_states[None, 1:, :2]-context.mean_states[..., :2], axis=-1)
            stalled = state[3] < .1 and np.linalg.norm(seed_states[-1, :2]-state[:2]) < .15
            seed_dyn_viol = max(0., float(np.max(problem.clearance - distance - dynamic_upper)))
            seed_stat_viol = max(0., float(np.max(static_depth - static_upper))) if problem.nstatic else 0.
            seed_seg = static_segment_clearance(seed_states, all_static, cfg['loss']['robot_radius'], 0.)
            seed_seg_bad = bool(seed_seg.size and np.min(seed_seg) < cfg['safety']['first_step_min_surface_gap'])
            if (stalled and np.any(distance < problem.clearance)) or seed_dyn_viol > 1e-6 or seed_stat_viol > 1e-6 or seed_seg_bad:
                seed_gap_violation = max(seed_dyn_viol, seed_stat_viol) + (1.0 if seed_seg_bad else 0.0)
                seed_specs = [
                    (base.limits['acceleration'][1], min(8, n), yaw)
                    for yaw in (-1.5, -.75, 0., .75, 1.5)
                ] + [
                    (base.limits['acceleration'][1], min(14, n), yaw)
                    for yaw in (-1.5, 1.5)
                ] + [
                    (base.limits['acceleration'][0], min(8, n), yaw)
                    for yaw in (-1.5, 0., 1.5)
                ]
                for accel, turn_n, yaw in seed_specs:
                    candidate = np.zeros((n, 2))
                    candidate[:, 0] = accel
                    candidate[:turn_n, 1] = np.clip(yaw, *base.limits['yaw_rate'])
                    candidate = project_controls(candidate, state[3], base)
                    path = rollout(state, candidate, h)
                    clearance = static_segment_clearance(path, all_static,
                                                          cfg['loss']['robot_radius'], 0.)
                    if clearance.size and np.min(clearance) < cfg['safety']['first_step_min_surface_gap']:
                        continue
                    dynamic_slack = np.maximum(problem.clearance-np.linalg.norm(
                        path[None, 1:, :2]-context.mean_states[..., :2], axis=-1), 0.)
                    wall_slack = (np.maximum(cfg['loss']['robot_radius']+problem.static_obstacles[:, None, 2]+
                        cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin', .005)-
                        np.linalg.norm(path[None, 1:, :2]-problem.static_obstacles[:, None, :2], axis=-1), 0.)
                        if problem.nstatic else np.empty((0, n)))
                    if problem.nstatic and np.any(wall_slack > static_upper):
                        continue
                    gap_violation = max(0., float(np.max(dynamic_slack-dynamic_upper)))
                    candidate_x = problem.pack(candidate, np.minimum(dynamic_slack,dynamic_upper), wall_slack)
                    candidate_value = problem.evaluate(candidate_x)
                    if (gap_violation < seed_gap_violation-1e-9 or
                            (gap_violation <= seed_gap_violation+1e-9 and candidate_value['objective'] < seed_value['objective'])):
                        x0, seed_value, seed_gap_violation = candidate_x, candidate_value, gap_violation
        bounds = Bounds(np.r_[bounds.lb, np.zeros(ns)],
                        np.r_[bounds.ub, [] if problem.condense_dynamic else dynamic_upper.ravel(),
                              [] if problem.condense_static else static_upper.ravel()])
        velocity = velocity_constraint(state, base)
        linear = LinearConstraint(np.column_stack([velocity.A, np.zeros((n, ns))]), velocity.lb, velocity.ub)
        constraints = [linear]
        if problem.no or len(problem.static_obstacles):
            constraints.append({"type": "ineq", "fun": lambda x: problem.evaluate(x)["constraint"],
                                "jac": lambda x: problem.evaluate(x)["constraint_jac"]})
        success, accepted, status, message, iterations, raw_violation = False, False, -1, "", 0, float("inf")
        reason = "solver_failure"
        best = None
        tolerance = cfg['solver']['constraint_tolerance']
        brake = np.zeros((n, 2))
        brake[:, 0] = base.limits['acceleration'][0]
        brake_states = rollout(state, project_controls(brake, state[3], base), h)

        def guarded_candidate(x, value):
            """Validate preset/iteration candidates against the entire scene."""
            if (not np.isfinite(x).all() or not np.isfinite(value['objective']) or
                    np.any(x < bounds.lb-1e-9) or np.any(x > bounds.ub+1e-9) or
                    self._violation(value, base, future_only) > tolerance or
                    np.any(value['static_slack'] > static_upper+tolerance)):
                return False
            path = value['states']
            if static_escape_violation(path, all_static, cfg['loss']['robot_radius'],
                    cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap']) > tolerance:
                return False
            if nd:
                first_gap = np.linalg.norm(path[1, :2]-context.mean_states[:, 0, :2], axis=-1)-cfg['loss']['robot_radius']-problem.obstacle_radii
                if np.min(first_gap) < cfg['safety']['first_step_min_surface_gap']:
                    return False
                if (np.max(value['slack'][:, 0]) > cfg['safety']['first_step_slack_limit'] and
                        not escape_better_than_braking(path, brake_states, context, problem.clearance,
                            cfg['loss']['robot_radius']+problem.obstacle_radii,
                            cfg['safety']['first_step_min_surface_gap'], base.model['dt'])):
                    return False
            return True

        terminal_seed_used = False
        terminal_x = None
        if static_escape:
            vector = goal-state[:2]
            distance = float(np.linalg.norm(vector))
            error = np.arctan2(np.sin(np.arctan2(vector[1], vector[0])-state[2]),
                               np.cos(np.arctan2(vector[1], vector[0])-state[2]))
            path = seed_value['states']
            inside = np.linalg.norm(path[:, :2]-goal, axis=1) <= base.simulation['position_tolerance']
            can_stop = bool(np.any(inside & (np.abs(path[:, 3]) <= base.simulation['speed_tolerance'])))
            if distance < .6 and (abs(error) > .45 or not can_stop):
                terminal_u = terminal_alignment_seed(state, goal, base)
                terminal_path = rollout(state, terminal_u, h)
                terminal_slack = (np.maximum(problem.clearance-np.linalg.norm(
                    terminal_path[None, 1:, :2]-context.mean_states[..., :2], axis=-1), 0.) if nd else np.empty((0, n)))
                terminal_x = problem.pack(terminal_u, terminal_slack, np.empty(0))
                terminal_value = problem.evaluate(terminal_x)
                stalled = (abs(state[3]) < .05 and distance > base.simulation['position_tolerance'] and
                           distance-float(np.linalg.norm(path[-1, :2]-goal)) < .02)
                if (guarded_candidate(terminal_x, terminal_value) and
                        (terminal_value['objective'] < seed_value['objective'] or stalled)):
                    x0, seed_value = terminal_x, terminal_value
                    terminal_seed_used = True
        homotopy = {'triggered': False, 'pre_screen_won': False, 'secondary_ran': False,
                    'secondary_won': False, 'rear_seed_name': None, 'primary_obj': None,
                    'secondary_obj': None, 'secondary_ms': 0.}
        rear_x, rear_value, crossing_index, rear_velocity = None, None, None, None
        if cfg['solver'].get('dual_homotopy_seed', False) and problem.no:
            distances = np.linalg.norm(seed_states[None, 1:, :2] - context.mean_states[..., :2], axis=-1)
            speeds = np.linalg.norm(context.mean_states[:, 0, 2:4], axis=1)
            nearest = distances.min(axis=1)
            eligible = np.flatnonzero((speeds >= .08) & (nearest < 2.5))
            if eligible.size:
                crossing_index = int(eligible[np.argmin(nearest[eligible])])
                rear_velocity = context.mean_states[crossing_index, 0, 2:4] / speeds[crossing_index]
                rear_point = context.mean_states[crossing_index, n//2, :2] - .8*rear_velocity
                direction = rear_point - state[:2]
                err = np.arctan2(np.sin(np.arctan2(direction[1], direction[0])-state[2]),
                                 np.cos(np.arctan2(direction[1], direction[0])-state[2]))
                sign = 1. if err >= 0 else -1.
                homotopy['triggered'] = True
                for name in ('rear_brake_yield', 'rear_steer_pass', 'hold_yield'):
                    u = np.zeros((n, 2)); pose = state.copy()
                    for k in range(n):
                        goal_angle = np.arctan2(goal[1]-pose[1], goal[0]-pose[0])-pose[2]
                        goal_turn = np.arctan2(np.sin(goal_angle), np.cos(goal_angle))
                        accel, yaw = base.limits['acceleration'][1], goal_turn
                        if name == 'rear_brake_yield' and k < 8:
                            accel, yaw = base.limits['acceleration'][0], sign*min(abs(err)/.8,.8)
                        elif name == 'rear_steer_pass':
                            if k < 6: accel = -.35
                            if k < 8: yaw = sign*min(abs(err)/.6,1.2)
                        elif name == 'hold_yield' and k < 10:
                            accel, yaw = base.limits['acceleration'][0], 0.
                        u[k] = project_controls([[accel, yaw]], pose[3], base, [h[k]])[0]
                        pose = step(pose, u[k], h[k])
                    u = project_controls(u, state[3], base, h)
                    path = rollout(state, u, h)
                    segment = static_segment_clearance(path, all_static, cfg['loss']['robot_radius'], 0.)
                    if segment.size and np.min(segment) < cfg['safety']['first_step_min_surface_gap']: continue
                    ds = np.maximum(problem.clearance - np.linalg.norm(path[None, 1:, :2]-context.mean_states[..., :2], axis=-1), 0.)
                    ws = np.maximum(cfg['loss']['robot_radius']+problem.static_obstacles[:, None, 2]+cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin', .005)-np.linalg.norm(path[None, 1:, :2]-problem.static_obstacles[:, None, :2], axis=-1), 0.)
                    if np.any(ws > static_upper): continue
                    cx = problem.pack(u, np.minimum(ds, dynamic_upper), ws)
                    cv = problem.evaluate(cx)
                    if guarded_candidate(cx, cv) and (rear_value is None or cv['objective'] < rear_value['objective']):
                        rear_x, rear_value = cx, cv
                        homotopy['rear_seed_name'] = name
                if (rear_value is not None and rear_value['objective'] < seed_value['objective'] and
                        self._violation(rear_value, base, future_only) <= self._violation(seed_value, base, future_only)):
                    x0, seed_value = rear_x.copy(), rear_value
                    homotopy['pre_screen_won'] = True
        seed_risk = seed_value['risk_cost']

        # Install a fully guarded candidate before the first solver callback.
        # This uses the same frozen risk samples as the subsequent optimisation.
        if static_escape:
            candidates = [x0]
            if terminal_x is not None:
                candidates.append(terminal_x)
            for accel in base.limits['acceleration']:
                for count in (min(8, n), min(14, n)):
                    for yaw in (base.limits['yaw_rate'][0], 0., base.limits['yaw_rate'][1]):
                        u = np.zeros((n, 2))
                        u[:, 0], u[:count, 1] = accel, yaw
                        u = project_controls(u, state[3], base)
                        path = rollout(state, u, h)
                        dynamic_slack = (np.maximum(problem.clearance-np.linalg.norm(
                            path[None, 1:, :2]-context.mean_states[..., :2], axis=-1), 0.) if nd else np.empty((0, n)))
                        candidates.append(problem.pack(u, dynamic_slack, np.empty(0)))
            for x in candidates:
                if np.any(x < bounds.lb-1e-9) or np.any(x > bounds.ub+1e-9):
                    continue
                value = problem.evaluate(x)
                if (best is None or value['objective'] < best[1]) and guarded_candidate(x, value):
                    best = (x.copy(), value['objective'])

        budget = (.085 if static_escape else
                  cfg['solver'].get('static_solve_budget', .12) if has_static else None)
        if online_budget is not None:
            budget = min(budget, online_budget) if budget is not None else online_budget

        def evaluate_for_solver(x):
            nonlocal best
            value = problem.evaluate(x)
            if (static_escape and np.isfinite(x).all() and np.isfinite(value['objective']) and
                    value['objective'] <= seed_value['objective'] and
                    (best is None or value['objective'] < best[1]) and
                    np.all(x >= bounds.lb-1e-9) and np.all(x <= bounds.ub+1e-9) and
                    self._violation(value, base, future_only) <= max(cfg['solver']['constraint_tolerance'], 1e-4) and
                    guarded_candidate(x, value)):
                best = (np.array(x, copy=True), value['objective'])
            if budget is not None and perf_counter() - start > budget:
                raise StaticSolveBudgetExceeded('solver time budget exceeded')
            return value
        if (problem.no or len(problem.static_obstacles)) and (has_static or online_budget is not None):
            constraints[-1] = {'type': 'ineq', 'fun': lambda x: evaluate_for_solver(x)['constraint'],
                               'jac': lambda x: evaluate_for_solver(x)['constraint_jac']}
        if static_escape and problem.nstatic and not problem.condense_static:
            # Give SLSQP a differentiable knot-level version of the independent
            # no-worsening guard, with a small allowance for segment interiors.
            initial_distance = np.linalg.norm(state[:2]-problem.static_obstacles[:, :2], axis=1)
            soft_invasion = surface < cfg['safety']['d_min']
            if np.any(soft_invasion):
                rows = np.flatnonzero(np.repeat(soft_invasion, min(3, n)))
                def escape_constraints(x):
                    val = evaluate_for_solver(x)
                    pos = val['states'][1:min(3, n)+1, :2]
                    distances = np.linalg.norm(pos[None, :, :]-problem.static_obstacles[:, None, :2], axis=2)
                    return (distances-initial_distance[:, None]+.0018).ravel()[rows]
                def escape_jac(x):
                    val = evaluate_for_solver(x)
                    offset = problem.no*n
                    jac = val['constraint_jac'][offset:].reshape(problem.nstatic,n,-1)[:, :min(3,n), :].copy()
                    jac[:, :, 2*n+nd:] = 0.
                    return jac.reshape(-1, jac.shape[-1])[rows]
                constraints.append({'type':'ineq', 'fun':escape_constraints, 'jac':escape_jac})
        solver_returned = retried = False
        try:
            budget_candidate = False
            escape_candidate = False
            solve_ftol = (1e-5 if (problem.no and has_static and not dyn_escaping_any)
                          else .0003 if (dyn_escaping_any or (static_escape and has_static))
                          else cfg['solver'].get('static_ftol', 1e-4)) if (has_static or problem.no > 1 or dyn_escaping_any) else cfg["solver"]["ftol"]
            scale, scaled_ftol = objective_scaling(seed_value, cfg['solver'], solve_ftol)
            while True:
                try:
                    if scale == 1.:
                        fun = lambda x: evaluate_for_solver(x)["objective"]
                        jac = lambda x: evaluate_for_solver(x)["gradient"]
                    else:
                        fun = lambda x: evaluate_for_solver(x)["objective"] / scale
                        jac = lambda x: evaluate_for_solver(x)["gradient"] / scale
                    raw = minimize(fun, x0, method="SLSQP", jac=jac, bounds=bounds, constraints=constraints,
                                   options={"maxiter": min(cfg["solver"]["max_iterations"], 55) if (has_static or problem.no > 1) else cfg["solver"]["max_iterations"],
                                            "ftol": scaled_ftol})
                    raw.fun = float(raw.fun) * scale
                except StaticSolveBudgetExceeded:
                    if best is None:
                        raise
                    budget_candidate = True
                    raw = SimpleNamespace(x=best[0], fun=best[1], success=True, status=9,
                                          message='budget candidate; SLSQP did not converge', nit=0)
                success, status, message, iterations = bool(raw.success), int(raw.status), str(raw.message), int(raw.nit)
                solver_returned = True
                repair_limit = max(cfg['solver']['constraint_tolerance'], 1e-4)
                raw_usable = status8_candidate = False
                raw_violation = float('inf')
                if np.isfinite(raw.x).all() and np.isfinite(raw.fun):
                    raw_value = problem.evaluate(raw.x)
                    raw_violation = self._violation(raw_value, base, future_only)
                    status8_candidate = (cfg['solver'].get('accept_status8', False) and status == 8 and
                                         not success and np.isfinite(raw_value['objective']) and
                                         raw_value['objective'] <= seed_value['objective'])
                    physical = constraint_violation(raw_value['states'][1:] if future_only else raw_value['states'],
                                                    raw_value['controls'], base)
                    raw_usable = ((success or status8_candidate) and physical <= cfg['solver']['constraint_tolerance'] and
                                  raw_violation <= repair_limit)
                if (status != 8 or raw_usable or retried or
                        cfg['solver'].get('objective_scale_mode') != 'status8_retry' or
                        (budget is not None and budget - (perf_counter() - start) < .015)):
                    break
                scale, scaled_ftol = objective_scaling(seed_value, cfg['solver'], solve_ftol, retry=True)
                retried = True
            primary_value = raw_value if np.isfinite(raw.x).all() and np.isfinite(raw.fun) else None
            if homotopy['triggered'] and primary_value is not None and np.isfinite(primary_value['objective']):
                homotopy['primary_obj'] = float(primary_value['objective'])
            if rear_x is not None and not homotopy['pre_screen_won']:
                front = False
                if raw_usable:
                    delta = raw_value['states'][1:, :2] - context.mean_states[crossing_index, :, :2]
                    cpa = int(np.argmin(np.linalg.norm(delta, axis=1)))
                    front = float(delta[cpa] @ rear_velocity) > 0.
                remaining = None if budget is None else budget-(perf_counter()-start)
                if ((remaining is None or remaining >= .025) and
                        (not raw_usable or front or raw_value['risk_cost'] > .05 or raw_value['slack_cost'] > 1.)):
                    homotopy['secondary_ran'] = True
                    secondary_start = perf_counter()
                    primary_best = best
                    try:
                        sec = minimize(fun, rear_x, method='SLSQP', jac=jac, bounds=bounds, constraints=constraints,
                                       options={'maxiter': min(25, cfg['solver']['max_iterations']), 'ftol': scaled_ftol})
                        if np.isfinite(sec.x).all():
                            sv = problem.evaluate(sec.x)
                            homotopy['secondary_obj'] = float(sv['objective']) if np.isfinite(sv['objective']) else None
                            phys = constraint_violation(sv['states'][1:] if future_only else sv['states'], sv['controls'], base)
                            if (guarded_candidate(sec.x, sv) and phys <= tolerance and
                                    self._violation(sv, base, future_only) <= repair_limit and
                                    (not raw_usable or sv['objective'] < raw_value['objective'] - 1e-6)):
                                raw, raw_value = sec, sv
                                raw_usable, status8_candidate, budget_candidate = True, False, False
                                success, status, message, iterations = bool(sec.success), int(sec.status), str(sec.message), int(sec.nit)
                                raw_violation = self._violation(sv, base, future_only)
                                homotopy['secondary_won'] = True
                    except StaticSolveBudgetExceeded:
                        pass
                    finally:
                        best = primary_best
                        homotopy['secondary_ms'] = (perf_counter()-secondary_start)*1000.
            if not raw_usable and not budget_candidate and static_escape and best is not None:
                escape_candidate = True
                raw_value = problem.evaluate(best[0])
                raw_violation = self._violation(raw_value, base, future_only)
                physical = constraint_violation(raw_value['states'][1:] if future_only else raw_value['states'],
                                                raw_value['controls'], base)
                status8_candidate = False
                message = f'escape candidate; {message}'
                raw_usable = (physical <= cfg['solver']['constraint_tolerance'] and raw_violation <= repair_limit)
            if np.isfinite(raw.x).all() and np.isfinite(raw.fun) or escape_candidate:
                # Small geometric residuals can be repaired by increasing the
                # corresponding nonnegative slacks. Never relax input or speed
                # limits, and recheck all constraints after repair.
                accepted = raw_usable
                if accepted:
                    controls = project_controls(raw_value["controls"], state[3], base)
                    repaired_states = rollout(state, controls, h)
                    slack = np.maximum(raw_value["slack"], 0)
                    if nd:
                        depth = problem.clearance-np.linalg.norm(repaired_states[None, 1:, :2]-context.mean_states[..., :2], axis=-1)
                        slack = np.maximum(0. if problem.condense_dynamic else slack, depth)
                    static_slack = np.maximum(raw_value['static_slack'], 0.)
                    if problem.nstatic:
                        depth = (cfg['loss']['robot_radius'] + problem.static_obstacles[:, None, 2] +
                                 cfg['safety']['d_min'] + cfg['safety'].get('static_knot_margin', .005) -
                                 np.linalg.norm(repaired_states[None, 1:, :2]-problem.static_obstacles[:, None, :2], axis=-1))
                        static_slack = np.maximum(static_slack, depth)
                    value = problem.evaluate(problem.pack(controls, slack, static_slack))
                    segment_clearance = static_segment_clearance(repaired_states, all_static,
                                                                 cfg['loss']['robot_radius'], cfg['safety']['d_min'])
                    hard_floor_failed = (static_escape and segment_clearance.size and
                        np.min(segment_clearance) < cfg['safety']['first_step_min_surface_gap']-cfg['safety']['d_min']-1e-10)
                    if hard_floor_failed:
                        accepted, reason = False, 'static_hard_floor_guard'
                    elif (self._violation(value, base, future_only) > cfg['solver']['constraint_tolerance'] or
                            np.any(static_slack > static_upper + cfg['solver']['constraint_tolerance']) or
                            np.any(slack > dynamic_upper + cfg['solver']['constraint_tolerance'])):
                        accepted, reason = False, 'repaired_constraint_guard'
                    elif (static_escape_violation(repaired_states, all_static, cfg['loss']['robot_radius'],
                                                  cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap']) if static_escape else
                          static_plan_violation(segment_clearance, cfg['safety']['d_min'],
                                                cfg['safety']['first_step_min_surface_gap'])) > cfg['solver']['constraint_tolerance']:
                        accepted, reason = False, 'static_segment_guard'
                    elif status8_candidate and (value['objective'] > seed_value['objective'] or
                            self._violation(value, base, future_only) > cfg['solver']['constraint_tolerance']):
                        accepted, reason = False, 'status8_repair_guard'
                    elif nd and np.min(np.linalg.norm(repaired_states[1, :2]-context.mean_states[:, 0, :2], axis=-1)
                                       -cfg["loss"]["robot_radius"]-problem.obstacle_radii) < cfg["safety"]["first_step_min_surface_gap"]:
                        accepted, reason = False, "first_step_mean_gap_guard"
                    elif nd and np.max(slack[:, 0]) > cfg["safety"]["first_step_slack_limit"]:
                        brake = np.zeros((n, 2))
                        brake[:, 0] = base.limits['acceleration'][0]
                        brake = project_controls(brake, state[3], base)
                        brake_states = rollout(state, brake, h)
                        if not escape_better_than_braking(repaired_states, brake_states, context, problem.clearance,
                                cfg['loss']['robot_radius'] + problem.obstacle_radii,
                                cfg['safety']['first_step_min_surface_gap'], base.model['dt']):
                            accepted, reason = False, "first_step_slack_guard"
            else:
                reason = "nonfinite_solution"
        except StaticSolveBudgetExceeded as exc:
            status, reason, message = 9, ('static_solve_budget' if has_static else 'dynamic_solve_budget'), str(exc)
        except (ValueError, FloatingPointError, RuntimeError, np.linalg.LinAlgError) as exc:
            message = f"{type(exc).__name__}: {exc}"
        if not accepted and static_escape and best is not None and solver_returned:
            fallback_value = problem.evaluate(best[0])
            if guarded_candidate(best[0], fallback_value):
                value = fallback_value
                controls, slack = value['controls'], value['slack']
                accepted, escape_candidate = True, not budget_candidate
                message = f'guarded fallback; {message}'
        if accepted:
            reason = 'budget_candidate' if budget_candidate else 'escape_candidate' if escape_candidate else ""
            if budget_candidate or escape_candidate:
                success = False
            self.seed_solver._last_controls = controls.copy()
            self.last_slack = slack.copy()
        else:
            braking = np.zeros((n, 2))
            braking[:, 0] = base.limits["acceleration"][0]
            controls = project_controls(braking, state[3], base)
            states = rollout(state, controls, h)
            slack = np.maximum(problem.clearance-np.linalg.norm(states[None, 1:, :2]-context.mean_states[..., :2], axis=-1), 0) if nd else np.empty((0, n))
            static_depth = (cfg['loss']['robot_radius'] + problem.static_obstacles[:, None, 2] + cfg['safety']['d_min'] + cfg['safety'].get('static_knot_margin', .005) -
                            np.linalg.norm(states[None, 1:, :2]-problem.static_obstacles[:, None, :2], axis=-1))
            static_slack = np.maximum(static_depth, 0.)
            value = problem.evaluate(problem.pack(controls, slack, static_slack))
            # A timed-out solve may retry from the prior solver seed. This is
            # only an initialization, never an executable retained plan;
            # every subsequent result is projected and checked from current state.
            if reason not in ('static_solve_budget', 'dynamic_solve_budget') or not warm:
                self.seed_solver._last_controls, self.last_slack = None, None
        if homotopy['triggered'] and homotopy['primary_obj'] is None:
            homotopy['primary_obj'] = float(value['objective']) if np.isfinite(value['objective']) else None
        elapsed = perf_counter()-start
        continuous = static_segment_clearance(value['states'], all_static,
                                              cfg['loss']['robot_radius'], cfg['safety']['d_min'])
        final_static = (static_escape_violation(value['states'], all_static, cfg['loss']['robot_radius'],
                                                cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap']) if static_escape else
                        static_plan_violation(continuous, cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap']))
        dynamic_floor_violation = max(0.,float(np.max(slack-dynamic_upper))) if nd else 0.
        final_violation = max(self._violation(value, base, future_only), final_static, dynamic_floor_violation)
        value['static_obstacle_count'] = problem.nstatic
        value['static_decision_variables'] = problem.nstatic_variables
        value['static_constraint_count'] = n if problem.condense_static and problem.nstatic else problem.nstatic*n
        value['dynamic_decision_variables'] = problem.ndynamic_variables
        value['dynamic_constraint_count'] = nd
        value['terminal_seed_used'] = terminal_seed_used
        if terminal_seed_used:
            message = f'terminal seed; {message}'
        if retried:
            message = STATUS8_RETRY_MESSAGE + message
        return IntegratedResult(controls.copy(), value["states"].copy(), slack.copy(), context, value,
                                bool(accepted), success, status, message, reason, elapsed, iterations,
                                problem.evaluations, warm, self.seed_solver._cold_restart, raw_violation,
                                final_violation, seed_risk, homotopy)

    @staticmethod
    def _violation(value, base, future_only=False):
        physical = constraint_violation(value["states"][1:] if future_only else value["states"], value["controls"], base)
        slack = max(0., float(-value["slack"].min())) if value["slack"].size else 0.
        if value['static_slack'].size:
            slack = max(slack, float(-value['static_slack'].min()))
        geometry = max(0., float(-value["constraint"].min())) if value["constraint"].size else 0.
        return max(physical, slack, geometry)
