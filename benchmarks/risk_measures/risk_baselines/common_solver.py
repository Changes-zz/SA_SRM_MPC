"""Single-shooting baseline MPC using the upstream dynamics and static model."""
from time import perf_counter
from types import SimpleNamespace
import numpy as np
from scipy.optimize import minimize

from mpc.mpc_solver import MPCSolver
from mpc.constraints import input_bounds, velocity_constraint, project_controls, constraint_violation
from mpc.robot_dynamics import rollout
from risk.monte_carlo import sample_obstacle_states
from . import zhu2019, groot2021, hakobyan2019, hakobyan2023
from .repo import evaluation as upstream_eval, solver as upstream_solver


class ScenarioSetupBudgetExceeded(RuntimeError):
    """A complete scenario constraint set could not be built in time."""


class BaselineCycleProblem:
    """Cached 40-control-variable objective and exact piecewise derivatives."""
    def __init__(self, state, goal, previous_control, context, config, static_obstacles=(),
                 obstacle_radii=None, linearization=None, scenario_batch=None, deadline=None):
        self.config, self.context = config, context
        self.state = np.asarray(state, float)
        self.n = config['base'].model['horizon']
        self.no = 0 if context is None else len(context.mean_states)
        self.radii = np.asarray(obstacle_radii if obstacle_radii is not None else
                                [config['loss']['obstacle_radius']] * self.no, float)
        self.static = upstream_eval.CycleProblem(state, goal, previous_control, None, config,
                            static_obstacles=static_obstacles, condense_dynamic=True, condense_static=True)
        upper = np.full((self.static.nstatic, self.n), np.inf)
        if self.static.nstatic:
            upper[:, :3] = max(0., config['safety'].get('static_knot_margin', .005) - .001)
            surface = np.linalg.norm(self.state[:2]-self.static.static_obstacles[:, :2], axis=1)-config['loss']['robot_radius']-self.static.static_obstacles[:, 2]
            depth = np.maximum(0., config['safety']['d_min']+config['safety'].get('static_knot_margin', .005)-surface)
            eligible = (surface >= config['safety']['first_step_min_surface_gap']) & (depth > upper[:, 0])
            cap = config['safety']['d_min']+config['safety'].get('static_knot_margin', .005)-config['safety']['first_step_min_surface_gap']
            upper[eligible, :3] = np.maximum(upper[eligible, :3], np.minimum(depth[eligible, None]+.002+max(0., self.state[3])*config['base'].model['dt'], cap))
        self.static.configure_static_floor(upper, config['safety']['first_step_min_surface_gap'], no_worsening=True)
        self.upper = upper
        self.last_x = self.last_value = None
        self.evaluations = 0
        self.method = config['baseline']['method']
        self.polygons = []
        self.polygon_empty_stages = 0
        if self.method == 'groot2021' and self.no:
            opt = config['baseline']
            if linearization is None:
                raise ValueError('scenario baseline requires a linearization trajectory')
            if scenario_batch is None:
                scenario_batch = groot2021.ScenarioBatch(sample_size=opt.get('sample_size', 53050))
            for j in range(self.no):
                row = []
                for k in range(self.n):
                    if deadline is not None and perf_counter() >= deadline:
                        raise ScenarioSetupBudgetExceeded('scenario polygon setup exceeded online budget')
                    cov = context.cov_states[j, k, :2, :2]
                    factor = np.linalg.cholesky(cov + 1e-12*np.eye(2))
                    radius = config['loss']['robot_radius'] + self.radii[j] + opt.get('d_min', 0.)
                    a, b, _, empty, _ = scenario_batch.polygon(linearization[k, :2], context.mean_states[j, k, :2], factor, radius,
                        checked_constraints=opt.get('checked_constraints', 150), removal_count=opt.get('removal_count', 50),
                        polygon_range=opt.get('polygon_range', 3.))
                    if deadline is not None and perf_counter() >= deadline:
                        raise ScenarioSetupBudgetExceeded('scenario polygon setup exceeded online budget')
                    self.polygon_empty_stages += int(empty)
                    row.append((a, b))
                self.polygons.append(row)

    def evaluate(self, x):
        x = np.asarray(x, float)
        if self.last_x is not None and np.array_equal(x, self.last_x):
            return self.last_value
        self.evaluations += 1
        value = dict(self.static.evaluate(x))
        states, sens = upstream_eval.rollout_sensitivities(self.state, x.reshape(self.n, 2), self.config['base'].model['dt'])
        opt, cfg, n, no = self.config['baseline'], self.config, self.n, self.no
        margins, grad, cost, cost_grad, report_risk = [], [], 0., np.zeros((n, 2)), 0.
        slack_matrix = np.zeros((no, n))
        if no:
            pos = states[None, 1:, :2]
            means = self.context.mean_states[..., :2]
            cov = self.context.cov_states[..., :2, :2]
            radius = cfg['loss']['robot_radius'] + self.radii[:, None] + opt.get('d_min', 0.)
            if self.method == 'zhu2019':
                m, g = zhu2019.margin_and_gradient(pos, means, cov, radius, opt.get('delta', .03))
                c, cg = zhu2019.potential_and_gradient(pos, means, radius, opt.get('potential_weight', .6), opt.get('potential_lambda', 10.), opt.get('potential_buffer', 1.4))
                cost, cost_grad = float(c.sum()), cg.sum(axis=0)
                report_risk = cost
            elif self.method == 'hakobyan2019':
                m, g = hakobyan2019.margin_and_gradient(pos, self.context.samples[..., :2], radius, opt.get('alpha', .95), opt.get('delta', .02))
                report_risk = float(np.sum(opt.get('delta', .02)-m))
            elif self.method == 'hakobyan2023':
                radius = radius + opt.get('r_s', .01)
                m, g = hakobyan2023.margin_and_gradient(pos, means, cov, radius, opt.get('alpha', .95), opt.get('theta', .01), opt.get('delta_ratio', .01))
                theta_scale = opt.get('theta', .01) / np.sqrt(1-opt.get('alpha', .95))
                distance = m + theta_scale + radius*np.sqrt(1-opt.get('delta_ratio', .01))
                report_risk = float(np.sum(np.maximum(0., radius**2 - np.maximum(0., np.maximum(distance, 0.)-theta_scale)**2)))
            elif self.method == 'groot2021':
                for j in range(no):
                    for k in range(n):
                        a, b = self.polygons[j][k]
                        mk = b - a @ states[k+1, :2]
                        gk = -a
                        margins.extend(mk)
                        grad.extend((k, item) for item in gk)
                        if len(mk):
                            slack_matrix[j, k] = max(0., float(-np.min(mk)))
                            hinge = np.maximum(0., opt.get('boundary_buffer', .2)-mk)
                            cost += opt.get('boundary_weight', .5) * float(hinge @ hinge)
                            cost_grad[k] -= 2*opt.get('boundary_weight', .5)*np.sum(hinge[:, None]*gk, axis=0)
                report_risk = cost
                m = np.asarray(margins)
            else:
                raise ValueError('unknown baseline method')
            weight = cfg['safety']['slack_weight']
            if self.method != 'groot2021':
                slack_matrix = np.maximum(0., -m)
                dstate = -2*weight*np.sum(slack_matrix[..., None]*g, axis=0)
                slack_cost = weight * float(np.sum(slack_matrix**2))
            else:
                s = np.maximum(0., -m)
                slack_cost = weight * float(s @ s)
                dstate = np.zeros((n, 2))
                for si, (k, gi) in zip(s, grad):
                    dstate[k] -= 2*weight*si*gi
            value['objective'] += cost + slack_cost
            value['gradient'] = value['gradient'] + np.einsum('ni,nik->k', dstate + cost_grad, sens[1:, :2])
            value['slack_cost'] += slack_cost
            value['risk_cost'] = report_risk
            value['slack'] = slack_matrix
            value['baseline_constraint_violated'] = bool(np.any(m < -1e-4))
            value['max_baseline_margin_violation'] = float(np.max(np.maximum(0., -m))) if np.size(m) else 0.
            rel = pos - means
            dist = np.linalg.norm(rel, axis=-1)
            unit = rel / np.maximum(dist[..., None], 1e-12)
            hard_floor = cfg['loss']['robot_radius'] + self.radii[:, None] + cfg['safety']['first_step_min_surface_gap']
            physical = dist - hard_floor
            jac = np.einsum('mni,nik->mnk', unit, sens[1:, :2]).reshape(no*n, 2*n)
            value['constraint'] = np.r_[physical.ravel(), value['constraint']]
            value['constraint_jac'] = np.vstack((jac, value['constraint_jac']))
        else:
            value['slack'] = slack_matrix
            value['risk_cost'] = 0.
            value['baseline_constraint_violated'] = False
            value['max_baseline_margin_violation'] = 0.
        value['polygon_empty_stages'] = self.polygon_empty_stages
        self.last_x, self.last_value = x.copy(), value
        return value


class BaselineIntegratedSolver:
    def __init__(self, config):
        self.config = config
        self.seed_solver = MPCSolver(config['base'])
        self.last_slack = None
        self.context_preparations = 0
        self.batch = (groot2021.ScenarioBatch(sample_size=config['baseline'].get('sample_size', 53050),
                                               seed=config['simulation']['sampling_seed'])
                      if config['baseline']['method'] == 'groot2021' else None)

    def prepare_context(self, predictions, rng):
        if not predictions:
            return None
        self.context_preparations += 1
        means = np.stack([p['mean_states'] for p in predictions])
        cov = np.stack([p['cov_states'] for p in predictions])
        sigma = np.sqrt(np.maximum(np.linalg.eigvalsh(cov[..., :2, :2])[..., -1], 0.))
        count = self.config['baseline'].get('sample_count', 64)
        samples = (np.stack([sample_obstacle_states(p, count, rng) for p in predictions])
                   if self.config['baseline']['method'] == 'hakobyan2019' else None)
        return SimpleNamespace(mean_states=means, cov_states=cov, samples=samples,
                               sigma=sigma, theta=np.zeros_like(sigma))

    def solve(self, robot_state, goal, previous_control, predictions, rng, *, allow_negative_initial=False,
              allow_above_limit_initial=False, static_obstacles=(), online_budget=None, obstacle_radii=None,
              static_escape=False):
        start = perf_counter()
        cfg, base = self.config, self.config['base']
        state = np.asarray(robot_state, float)
        goal_array, previous_array = np.asarray(goal, float), np.asarray(previous_control, float)
        if (state.shape != (4,) or goal_array.shape != (2,) or previous_array.shape != (2,) or
                not all(np.isfinite(v).all() for v in (state, goal_array, previous_array))):
            raise ValueError('invalid integrated solver input')
        speed_min, speed_max = base.limits['speed']
        if ((state[3] < speed_min and not allow_negative_initial) or
                (state[3] > speed_max and not allow_above_limit_initial) or
                state[3] + base.model['dt']*base.limits['acceleration'][1] < speed_min-1e-12 or
                state[3] + base.model['dt']*base.limits['acceleration'][0] > speed_max+1e-12):
            raise ValueError('invalid initial speed')
        goal = goal_array
        all_static = np.asarray(static_obstacles, dtype=float)
        if not all_static.size:
            all_static = np.empty((0, 3))
        if (all_static.ndim != 2 or all_static.shape[1] != 3 or
                not np.isfinite(all_static).all() or np.any(all_static[:, 2] <= 0)):
            raise ValueError('static obstacles must be finite (x, y, positive radius) rows')
        has_static = bool(len(all_static))
        n, dt = base.model['horizon'], base.model['dt']
        active_static = all_static
        if has_static:
            v_upper = np.minimum(speed_max, np.maximum(0., state[3]) + np.arange(n)*base.limits['acceleration'][1]*dt)
            v_upper[0] = abs(state[3])
            max_reach = float(np.sum(v_upper)*dt)
            margin = cfg['safety']['d_min'] + cfg['safety'].get('static_knot_margin', .005)
            surface = np.linalg.norm(all_static[:, :2]-state[:2], axis=1)-cfg['loss']['robot_radius']-all_static[:, 2]
            active_static = all_static[surface-margin <= max_reach+1e-6]
        selected_static = all_static if static_escape else active_static
        context = self.prepare_context(predictions, rng)
        seed, warm = self.seed_solver._initial_guess(state, goal)
        seed = project_controls(seed, state[3], base)
        seed_states = rollout(state, seed, dt)
        static_seed_priority = False
        goal_turn_seed_used = False
        if static_escape and len(selected_static):
            surface = np.linalg.norm(state[:2]-selected_static[:, :2], axis=1)-cfg['loss']['robot_radius']-selected_static[:, 2]
            seed_gap = upstream_eval.static_segment_clearance(seed_states, selected_static, cfg['loss']['robot_radius'], 0.)
            nearby = np.min(surface) < cfg['safety']['d_min']+.15
            if ((nearby and (not warm or np.min(surface) < cfg['safety']['d_min']+.001)) or
                    (seed_gap.size and np.min(seed_gap) < cfg['safety']['first_step_min_surface_gap'])):
                nearest = selected_static[int(np.argmin(surface)), :2]
                away_angle = np.arctan2(state[1]-nearest[1], state[0]-nearest[0])
                diff = np.arctan2(np.sin(away_angle-state[2]), np.cos(away_angle-state[2]))
                count = min(8, n)
                seed[:count, 0] = base.limits['acceleration'][0]
                seed[:count, 1] = base.limits['yaw_rate'][1] if diff >= 0 else base.limits['yaw_rate'][0]
                seed = project_controls(seed, state[3], base)
                seed_states = rollout(state, seed, dt)
                static_seed_priority = True
        if static_escape and not static_seed_priority:
            goal_vector = goal-state[:2]
            goal_distance = float(np.linalg.norm(goal_vector))
            goal_diff = np.arctan2(np.sin(np.arctan2(goal_vector[1], goal_vector[0])-state[2]),
                                   np.cos(np.arctan2(goal_vector[1], goal_vector[0])-state[2]))
            progress = goal_distance-float(np.linalg.norm(goal-seed_states[-1, :2]))
            if goal_distance >= .6 and state[3] < .05 and abs(goal_diff) > np.pi/3 and progress < .02:
                yaw = base.limits['yaw_rate'][1] if goal_diff > 0 else base.limits['yaw_rate'][0]
                turn_steps = min(n, int(np.ceil(abs(goal_diff)/(abs(yaw)*dt))))
                seed = np.zeros((n, 2))
                seed[:turn_steps, 0], seed[:turn_steps, 1] = base.limits['acceleration'][0], yaw
                if turn_steps < n:
                    seed[turn_steps-1, 1] = (goal_diff-yaw*dt*(turn_steps-1))/dt
                    seed[turn_steps:, 0] = base.limits['acceleration'][1]
                seed = project_controls(seed, state[3], base)
                seed_states = rollout(state, seed, dt)
                goal_turn_seed_used = True
        budget = (.085 if static_escape else cfg['solver'].get('static_solve_budget', .12) if has_static else None)
        if online_budget is not None:
            budget = min(budget, online_budget) if budget is not None else online_budget
        deadline = start+budget if budget is not None else None
        try:
            problem = BaselineCycleProblem(state, goal, previous_control, context, cfg, selected_static, obstacle_radii,
                                           linearization=seed_states[1:], scenario_batch=self.batch, deadline=deadline)
        except ScenarioSetupBudgetExceeded as exc:
            # No incomplete polygon may become an executable plan. Return a
            # rejected braking result; the ROS supervisor handles the stop.
            brake = np.zeros((n, 2))
            brake[:, 0] = base.limits['acceleration'][0]
            controls = project_controls(brake, state[3], base)
            states = rollout(state, controls, dt)
            fallback = upstream_eval.CycleProblem(state, goal, previous_control, None, cfg,
                                                   condense_static=True, condense_dynamic=True).evaluate(controls.ravel())
            fallback.update(risk_cost=0., risk_unavailable=True, baseline_constraint_violated=True,
                            max_baseline_margin_violation=float('inf'), scenario_setup_budget_exceeded=True,
                            static_seed_priority=static_seed_priority, goal_turn_seed_used=goal_turn_seed_used,
                            terminal_seed_used=False)
            slack = np.zeros((0 if context is None else len(context.mean_states), n))
            self.seed_solver._last_controls = self.last_slack = None
            return upstream_solver.IntegratedResult(controls, states, slack, context, fallback,
                    False, False, 9, str(exc), 'scenario_setup_budget', perf_counter()-start, 0, 0,
                    warm, self.seed_solver._cold_restart, float('inf'), float('inf'), 0.)
        x0 = seed.ravel()
        bounds = input_bounds(base)
        velocity = velocity_constraint(state, base)
        tolerance = cfg['solver']['constraint_tolerance']
        def valid(v):
            if not (np.isfinite(v['objective']) and np.isfinite(v['controls']).all() and
                    np.isfinite(v['states']).all() and np.isfinite(v['constraint']).all()):
                return float('inf')
            physical = constraint_violation(v['states'][1:] if allow_negative_initial or allow_above_limit_initial else v['states'], v['controls'], base)
            violation = max(0., float(-np.min(v['constraint']))) if len(v['constraint']) else 0.
            static_v = upstream_solver.static_escape_violation(v['states'], all_static, cfg['loss']['robot_radius'], cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap']) if static_escape else upstream_solver.static_plan_violation(upstream_eval.static_segment_clearance(v['states'], all_static, cfg['loss']['robot_radius'], cfg['safety']['d_min']), cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap'])
            return max(physical, violation, static_v)
        seed_value = problem.evaluate(x0)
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
                terminal_x = upstream_solver.terminal_alignment_seed(state, goal, base).ravel()
                terminal_value = problem.evaluate(terminal_x)
                stalled = (abs(state[3]) < .05 and distance > base.simulation['position_tolerance'] and
                           distance-float(np.linalg.norm(path[-1, :2]-goal)) < .02)
                if valid(terminal_value) <= tolerance and (terminal_value['objective'] < seed_value['objective'] or stalled):
                    x0, seed_value = terminal_x, terminal_value
                    terminal_seed_used = True
        best = None
        preset_candidates_evaluated = 0
        candidates = [x0]
        if static_escape:
            if terminal_x is not None:
                candidates.append(terminal_x)
            for accel in base.limits['acceleration']:
                for count in (min(8, n), min(14, n)):
                    for yaw in (base.limits['yaw_rate'][0], 0., base.limits['yaw_rate'][1]):
                        u = np.zeros((n, 2))
                        u[:, 0], u[:count, 1] = accel, yaw
                        candidates.append(project_controls(u, state[3], base).ravel())
        for x in candidates:
            if preset_candidates_evaluated and deadline is not None and perf_counter() >= deadline:
                break
            if np.any(x < bounds.lb-1e-9) or np.any(x > bounds.ub+1e-9):
                continue
            candidate = problem.evaluate(x)
            preset_candidates_evaluated += 1
            if (best is None or candidate['objective'] < best[1]['objective']) and valid(candidate) <= tolerance:
                best = [x.copy(), candidate]
        class Budget(Exception): pass
        def evaluate(x):
            nonlocal best
            v = problem.evaluate(x)
            if np.isfinite(v['objective']) and (best is None or v['objective'] < best[1]['objective']) and valid(v) <= tolerance:
                best = [np.array(x, copy=True), v]
            if deadline is not None and perf_counter() >= deadline:
                raise Budget()
            return v
        constraints = [velocity]
        if len(seed_value['constraint']):
            constraints.append({'type': 'ineq', 'fun': lambda x: evaluate(x)['constraint'], 'jac': lambda x: evaluate(x)['constraint_jac']})
        dyn_escaping_any = False
        if static_escape and context is not None:
            radii = problem.radii
            hold = min(3, n)*dt
            relative_speed = speed_max+np.linalg.norm(context.mean_states[:, 0, 2:], axis=1)
            nominal_gap = max(cfg['safety']['d_min'], cfg['safety']['first_step_min_surface_gap'])+hold*relative_speed
            pos1 = state[:2]+state[3]*np.array([np.cos(state[2]), np.sin(state[2])])*dt
            gap1 = np.linalg.norm(pos1-context.mean_states[:, 0, :2], axis=1)-cfg['loss']['robot_radius']-radii
            _, escaping = upstream_solver.dynamic_escape_floors(gap1, nominal_gap, cfg['safety']['first_step_min_surface_gap'], n, dt)
            dyn_escaping_any = bool(np.any(escaping))
        solve_ftol = ((1e-5 if problem.no and has_static and not dyn_escaping_any
                       else .0003 if dyn_escaping_any or (static_escape and has_static)
                       else cfg['solver'].get('static_ftol', 1e-4))
                      if has_static or problem.no > 1 or dyn_escaping_any else cfg['solver']['ftol'])
        scale, ftol = upstream_solver.objective_scaling(seed_value, cfg['solver'], solve_ftol)
        try:
            raw = minimize(lambda x: evaluate(x)['objective']/scale, x0, jac=lambda x: evaluate(x)['gradient']/scale,
                           method='SLSQP', bounds=bounds, constraints=constraints,
                           options={'maxiter': min(cfg['solver']['max_iterations'], 55) if has_static or problem.no > 1 else cfg['solver']['max_iterations'], 'ftol': ftol})
            candidate = problem.evaluate(raw.x)
            candidate_valid = valid(candidate) <= tolerance
            if candidate_valid and (best is None or candidate['objective'] < best[1]['objective']):
                best = [np.array(raw.x, copy=True), candidate]
            success, status, msg, nit = bool(raw.success and candidate_valid), int(raw.status), str(raw.message), int(raw.nit)
        except Budget:
            success, status, msg, nit = False, 9, 'solver time budget exceeded', 0
        except (ValueError, FloatingPointError, RuntimeError, np.linalg.LinAlgError) as exc:
            success, status, msg, nit = False, -1, f'{type(exc).__name__}: {exc}', 0
        accepted = best is not None
        if accepted:
            controls = best[1]['controls'].copy()
            value = best[1]
            self.seed_solver._last_controls = controls.copy()
            self.last_slack = value['slack'].copy()
            reason = '' if success else 'budget_candidate' if status == 9 else 'escape_candidate'
        else:
            brake = np.zeros_like(seed)
            brake[:, 0] = base.limits['acceleration'][0]
            controls = project_controls(brake, state[3], base)
            value = problem.evaluate(controls.ravel())
            reason = 'no_guarded_candidate'
            self.seed_solver._last_controls = self.last_slack = None
        viol = valid(value)
        value.update(static_seed_priority=static_seed_priority, goal_turn_seed_used=goal_turn_seed_used,
                     terminal_seed_used=terminal_seed_used, preset_candidates_evaluated=preset_candidates_evaluated,
                     static_obstacle_count=problem.static.nstatic, solve_ftol=solve_ftol)
        elapsed = perf_counter()-start
        return upstream_solver.IntegratedResult(controls, value['states'], value['slack'], context, value,
                   accepted, success, status, msg, reason, elapsed, nit, problem.evaluations, warm,
                   self.seed_solver._cold_restart, viol, viol, seed_value['risk_cost'])
