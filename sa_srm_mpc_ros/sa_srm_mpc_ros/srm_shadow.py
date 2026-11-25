"""Stage 4 shadow computation; this module never publishes control commands."""
import math
import numpy as np

from integration.settings import load_config
from integration.solver import IntegratedSolver
from prediction.kalman_filter import transition_matrix, acceleration_process_covariance
from risk.monte_carlo import validate_prediction
from mpc.robot_dynamics import step


def align_prediction(distribution, robot_stamp, config):
    """Advance a valid posterior to robot time, then forecast Stage 4 steps."""
    stamp = distribution['stamp']
    end = distribution['valid_until']
    q = distribution['acceleration_std']
    dt = config['model']['dt']
    if (not distribution['valid'] or distribution['frame'] != 'world' or
            not all(math.isfinite(float(x)) for x in (stamp, end, q, robot_stamp)) or
            robot_stamp < stamp or robot_stamp >= end or q < 0 or
            abs(q - config['filter']['acceleration_std']) > 1e-12 or
            abs(distribution['forecast_dt'] - dt) > 1e-12):
        raise ValueError('invalid, future, stale or mismatched obstacle distribution')
    mean = np.asarray(distribution['mean'], dtype=float)
    cov = np.asarray(distribution['covariance'], dtype=float)
    validate_prediction({'mean_states': mean.reshape(1, 4), 'cov_states': cov.reshape(1, 4, 4)})
    elapsed = robot_stamp - stamp
    if elapsed > 0:
        a = transition_matrix(elapsed)
        mean = a @ mean
        cov = a @ cov @ a.T + acceleration_process_covariance(elapsed, q)
    a = transition_matrix(dt)
    process = acceleration_process_covariance(dt, q)
    means, covariances = [], []
    for _ in range(config['model']['horizon']):
        mean = a @ mean
        cov = a @ cov @ a.T + process
        cov = (cov + cov.T) / 2
        means.append(mean.copy())
        covariances.append(cov.copy())
    return {'mean_states': np.asarray(means), 'cov_states': np.asarray(covariances)}


def recheck_remaining_plan(plan, state, now, end, obstacles, config, speed_limit):
    """Conservative zero-slack recheck of the parent's actual remaining plan.

    This checks the CV posterior and piecewise Euler model, including the
    closest point inside each partial control segment. It is not a bound on
    unmodelled tracking error or a guarantee against a stochastic collision.
    """
    dt = float(config['model']['dt'])
    start = float(state.stamp)
    origin = float(plan.request.state.stamp)
    controls = np.asarray(plan.controls, dtype=float)
    if (not math.isfinite(now) or not math.isfinite(end) or not math.isfinite(start) or
            not math.isfinite(speed_limit) or speed_limit <= 0 or
            not plan.accepted or not plan.success or not origin <= start <= now < end or end-start <= 1e-9 or
            controls.ndim != 2 or controls.shape[1] != 2 or
            len(controls) < 1 or end > origin + len(controls)*dt + 1e-10 or
            not np.isfinite(controls).all() or not obstacles):
        raise ValueError('invalid remaining plan interval or controls')
    base, loss, safety = config['base'], config['loss'], config['safety']
    if (np.any(controls[:, 0] < base.limits['acceleration'][0]) or
            np.any(controls[:, 0] > base.limits['acceleration'][1]) or
            np.any(controls[:, 1] < base.limits['yaw_rate'][0]) or
            np.any(controls[:, 1] > base.limits['yaw_rate'][1])):
        raise ValueError('invalid old plan controls')
    old_ids = [o['id'] for o in plan.request.obstacles]
    if (len(old_ids) != len(set(old_ids)) or len(obstacles) != len(old_ids) or
            {o['id'] for o in obstacles} != set(old_ids)):
        raise ValueError('obstacle identity changed')
    posterior = []
    for o in obstacles:
        stamp, until, q, forecast_dt = (float(o['stamp']), float(o['valid_until']),
                                        float(o['acceleration_std']), float(o['forecast_dt']))
        if (o['valid'] is not True or o['frame'] != 'world' or o.get('stamp_basis') != 'gazebo_world_update' or
                not all(math.isfinite(v) for v in (stamp, until, q, forecast_dt)) or not stamp <= start < until or
                end > until + 1e-10 or abs(q-config['filter']['acceleration_std']) > 1e-12 or
                abs(forecast_dt-dt) > 1e-12):
            raise ValueError('latest posterior is future, expired or mismatched')
        mean = np.asarray(o['mean'], dtype=float)
        cov = np.asarray(o['covariance'], dtype=float)
        validate_prediction({'mean_states': mean.reshape(1, 4), 'cov_states': cov.reshape(1, 4, 4)})
        if start > stamp:
            a = transition_matrix(start-stamp)
            mean = a @ mean
            cov = a @ cov @ a.T + acceleration_process_covariance(start-stamp, q)
        posterior.append((mean, cov, q))
    robot = np.array([state.x, state.y, state.yaw, state.v], dtype=float)
    if not np.isfinite(robot).all():
        raise ValueError('invalid robot state')
    radius = loss['robot_radius'] + loss['obstacle_radius']
    static = np.asarray(config.get('static_obstacles', []), dtype=float).reshape(-1, 3)
    quantile = math.sqrt(-2*math.log(safety['delta']))
    minimum_margin = float('inf')
    initial_in_bounds = 0. <= robot[3] <= speed_limit
    times = [start]
    t = start
    while t < end-1e-10:
        idx = min(int((t-origin+1e-10)/dt), len(controls)-1)
        next_t = min(end, origin+(idx+1)*dt)
        if next_t <= t+1e-10:
            raise ValueError('invalid control segment')
        u = controls[idx]
        next_robot = step(robot, u, next_t-t)
        for obstacle in static:
            relative = robot[:2]-obstacle[:2]
            segment = next_robot[:2]-robot[:2]
            squared = float(segment @ segment)
            fraction = float(np.clip(-relative @ segment/squared, 0., 1.)) if squared > 0 else 0.
            clearance = loss['robot_radius'] + obstacle[2] + safety['d_min']
            minimum_margin = min(minimum_margin, float(np.linalg.norm(relative + fraction*segment))-clearance)
        if t < start+dt < next_t:
            v_at_dt = robot[3] + u[0]*(start+dt-t)
            if not -1e-10 <= v_at_dt <= speed_limit+1e-10:
                raise ValueError('old plan violates future velocity bounds')
        if ((initial_in_bounds or next_t >= start+dt-1e-10) and
                not -1e-10 <= next_robot[3] <= speed_limit+1e-10):
            raise ValueError('old plan violates future velocity bounds')
        for mean, cov, q in posterior:
            def predict(at):
                tau = at-start
                if tau <= 1e-12:
                    return mean, cov
                a = transition_matrix(tau)
                return a @ mean, a @ cov @ a.T + acceleration_process_covariance(tau, q)
            m0, c0 = predict(t)
            m1, c1 = predict(next_t)
            r0 = robot[:2]-m0[:2]
            r1 = next_robot[:2]-m1[:2]
            direction = r1-r0
            denom = float(direction @ direction)
            fraction = float(np.clip(-r0 @ direction/denom, 0., 1.)) if denom > 0 else 0.
            distance = float(np.linalg.norm(r0+fraction*direction))
            sigma = math.sqrt(max(0., float(np.linalg.eigvalsh(c0[:2, :2])[-1]),
                                  float(np.linalg.eigvalsh(c1[:2, :2])[-1])))
            required = max(radius+safety['first_step_min_surface_gap'],
                           radius+safety['d_min']+quantile*sigma)
            minimum_margin = min(minimum_margin, distance-required)
        robot, t = next_robot, next_t
        times.append(t)
    return {'safe': minimum_margin >= 0., 'min_margin': minimum_margin,
            'times': times, 'end': end, 'plan_id': plan.request.plan_id}


class ShadowEngine:
    def __init__(self, config_path):
        self.config = load_config(config_path)
        self.solver = IntegratedSolver(self.config)
        self.maximum_speed = self.config['base'].limits['speed'][1]
        self.last_speed_limit = None

    def solve(self, request):
        state = request['state']
        limit = float(request['speed_limit'])
        lower = self.config['base'].limits['speed'][0]
        if not math.isfinite(limit) or not lower < limit <= self.maximum_speed:
            raise ValueError('invalid controller speed limit')
        if self.last_speed_limit is not None and limit != self.last_speed_limit:
            self.solver.seed_solver._last_controls = None
            self.solver.last_slack = None
        self.config['base'].limits['speed'] = [lower, limit]
        budget = request.get('solve_budget')
        if budget is not None and (not math.isfinite(float(budget)) or float(budget) <= 0):
            raise ValueError('invalid solve budget')
        self.last_speed_limit = limit
        predictions = [align_prediction(x, request['stamp'], self.config) for x in request['obstacles']]
        seed = request['seed']
        result = self.solver.solve(state, request['goal'], request['previous'], predictions,
                                   np.random.default_rng(seed), allow_negative_initial=True,
                                   allow_above_limit_initial=True,
                                   online_budget=(.9*float(budget) if budget is not None else None),
                                   static_obstacles=self.config.get('static_obstacles', []))
        return {'request': request, 'predictions': [{k: v.tolist() for k, v in p.items()} for p in predictions],
                'accepted': result.accepted, 'solver_success': result.solver_success,
                'status': result.status, 'iterations': result.iterations,
                'raw_violation': result.raw_violation if math.isfinite(result.raw_violation) else None,
                'first_step_slack': float(np.max(result.slack[:, 0])) if result.slack.size else 0.,
                'fallback_reason': result.fallback_reason, 'message': result.message,
                'solve_seconds': result.solve_seconds, 'warm_started': result.warm_started,
                'controls': result.controls.tolist(), 'states': result.states.tolist(),
                'risk_cost': result.components['risk_cost'],
                'theta': result.context.theta.tolist() if result.context is not None else [],
                'sigma': result.context.sigma.tolist() if result.context is not None else [],
                'violation': result.violation}
