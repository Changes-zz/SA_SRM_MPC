#!/usr/bin/env python3
"""Build and audit the isolated crossing horizon experiment."""
import argparse
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess

import yaml

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
SRC = OUT/'experiment_src'
GAZEBO = 'sa_srm_mpc_gazebo'
ROS = 'sa_srm_mpc_ros'
OVERLAY = OUT/'launch_overlay'
HORIZONS = (20, 25, 30, 35, 40, 50, 70, 90)
REFERENCE = ROOT/'results/59_rviz_report_videos_20261201/protected_sha256.json'
TREES = (
    (ROOT/'integration', SRC/'integration'),
    (ROOT/ROS/ROS, SRC/ROS),
    (ROOT/GAZEBO/'launch', OVERLAY/'share'/GAZEBO/'launch'),
)



@dataclass(frozen=True)
class TrialProfile:
    world: str
    rtf: float
    solve_budget_s: float
    plan_steps: int
    max_seconds: float
    max_observation_age_s: float


@dataclass(frozen=True)
class Optimization:
    steps: int
    dt: float
    config_dir: str
    profile: TrialProfile
    multiseed: bool = False


REALTIME = TrialProfile('scene1_rtf10.world', 1., .5, 3, 120., .6)
OPTIMIZATIONS = {
    'opt_dt02_T4.0_N20': Optimization(20, .2, 'opt_dt02_20', REALTIME),
    'opt_dt02_T5.0_N25': Optimization(25, .2, 'opt_dt02_25', REALTIME),
    'opt_multiseed_T2.0_N20': Optimization(
        20, .1, 'opt_multiseed_20', TrialProfile('scene1_rtf05.world', .5, 2., 3, 180., .5), True),
}


def trial_profile(steps):
    if steps not in HORIZONS:
        raise ValueError(f'Unsupported horizon: {steps}')
    if steps <= 40:
        return TrialProfile('scene1_rtf05.world', .5, 2., 3 if steps <= 30 else 4, 180., .5)
    return TrialProfile('scene1_slow.world', .2, 5., 6, 450., 1.5)


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False)+'\n')


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git_snapshot():
    def git(*args):
        return subprocess.check_output(['git', *args], cwd=ROOT)

    return {
        'head': git('rev-parse', 'HEAD').decode().strip(),
        'tracked_status': git('-c', 'core.quotepath=false', 'status', '--short', '-uno').decode().splitlines(),
        'unstaged_diff_sha256': hashlib.sha256(git('diff', '--binary', '--')).hexdigest(),
        'staged_diff_sha256': hashlib.sha256(git('diff', '--cached', '--binary', '--')).hexdigest(),
    }


def provenance(prepare):
    reference = json.loads(REFERENCE.read_text())
    protected = {name: sha256(ROOT/name) for name in reference}
    protected_path, git_path = OUT/'protected_sha256.json', OUT/'initial_git_state.json'
    start_git = git_snapshot()
    if prepare and not protected_path.exists():
        write_json(protected_path, protected)
        write_json(git_path, start_git)
    expected = json.loads(protected_path.read_text())
    changed = [name for name in expected.keys() | protected.keys() if expected.get(name) != protected.get(name)]
    if changed or start_git != json.loads(git_path.read_text()):
        raise RuntimeError(f'Baseline changed since preparation. Checksum differences: {sorted(changed)}. '
                           'Compare the current Git state with initial_git_state.json.')
    receipt = {
        'protected_files_verified': len(protected),
        'historical_manifest_differences_at_start': sorted(
            name for name in reference if reference[name] != protected[name]),
        'tracked_changes_added': False,
        'initial_tracked_status': start_git['tracked_status'],
    }
    write_json(OUT/'isolation_verification.json', receipt)
    print(f'Verified {len(protected)} protected files and the starting tracked Git state')


def replace(source, edits):
    for old, new in edits:
        if source.count(old) != 1:
            raise RuntimeError(f'Expected exactly one occurrence of {old!r}')
        source = source.replace(old, new)
    return source


def edit(path, *edits):
    path.write_text(replace(path.read_text(), edits))


def link(path, target):
    if path.is_symlink() and os.readlink(path) == str(target):
        return
    if path.exists() or path.is_symlink():
        raise FileExistsError(path)
    path.symlink_to(target)


def copy_tree(source, dest):
    # Prevent mismatched bytecode or local editor artifacts in the copied package.
    shutil.copytree(source, dest, dirs_exist_ok=True,
                    ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))


def adapt_solver():
    edit(SRC/'integration/evaluation.py',
         ('                 "states": states, "controls": controls, "slack": slack, "static_slack": static_slack,',
          '''                 "dynamic_slack_cost": float(cfg["safety"]["slack_weight"] * np.sum(slack * slack)),
                 "static_slack_cost": float(cfg["safety"]["slack_weight"] * np.sum(static_slack * static_slack)),
                 "weighted_risk_cost": float(cfg["risk"]["weight"] * jr),
                 "clearance": self.clearance,
                 "states": states, "controls": controls, "slack": slack, "static_slack": static_slack,'''))
    edit(SRC/'integration/solver.py',
         ("        def evaluate_for_solver(x):",
          '''        budget = (cfg['solver'].get('escape_solve_budget', .085) if static_escape else
                  cfg['solver'].get('static_solve_budget', .12) if has_static else None)
        if online_budget is not None:
            budget = min(budget, online_budget) if budget is not None else online_budget

        homotopy = None
        best_alternative = None
        if problem.no and cfg['solver'].get('homotopy_multiseed', False):
            homotopy = {'seeds_evaluated': 1, 'guarded_seeds': int(guarded_candidate(x0, seed_value)),
                        'polish_attempted': False, 'polish_success': False, 'selected': 'nominal'}
            braking_steps = min(8, n)
            accelerate = np.zeros((n, 2))
            accelerate[:, 0] = base.limits['acceleration'][1]
            yield_seed = accelerate.copy()
            yield_seed[:braking_steps, 0] = base.limits['acceleration'][0]
            error = np.arctan2(goal[1]-state[1], goal[0]-state[0])-state[2]
            remaining_yaw = np.arctan2(np.sin(error), np.cos(error))
            dt = base.model['dt']
            for j in range(braking_steps):
                omega = np.clip(remaining_yaw/dt, *base.limits['yaw_rate'])
                yield_seed[j, 1] = omega
                remaining_yaw -= omega*dt
            right, left = accelerate.copy(), accelerate.copy()
            right[:min(6, n), 1], left[:min(6, n), 1] = -.6, .6

            def homotopy_guard(x, candidate):
                if (np.any(candidate['slack'] > dynamic_upper+tolerance) or
                        not guarded_candidate(x, candidate)):
                    return False
                if static_escape:
                    return True
                gaps = static_segment_clearance(candidate['states'], all_static, cfg['loss']['robot_radius'],
                                                cfg['safety']['d_min'])
                return static_plan_violation(gaps, cfg['safety']['d_min'],
                                             cfg['safety']['first_step_min_surface_gap']) <= tolerance

            for label, guess in (('yield', yield_seed), ('right', right), ('left', left)):
                u = project_controls(guess, state[3], base)
                path = rollout(state, u, dt)
                dynamic = np.maximum(problem.clearance-np.linalg.norm(
                    path[None, 1:, :2]-context.mean_states[..., :2], axis=-1), 0.)
                walls = np.maximum(cfg['loss']['robot_radius']+problem.static_obstacles[:, None, 2]+
                    cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin', .005)-
                    np.linalg.norm(path[None, 1:, :2]-problem.static_obstacles[:, None, :2], axis=-1), 0.)
                x = problem.pack(u, dynamic, walls)
                candidate = problem.evaluate(x)
                homotopy['seeds_evaluated'] += 1
                if homotopy_guard(x, candidate):
                    homotopy['guarded_seeds'] += 1
                    if best_alternative is None or candidate['objective'] < best_alternative[2]['objective']:
                        best_alternative = (label, x, candidate)

        def evaluate_for_solver(x):'''),
         ("""            budget = (.085 if static_escape else
                      cfg['solver'].get('static_solve_budget', .12) if has_static else None)
            if online_budget is not None:
                budget = min(budget, online_budget) if budget is not None else online_budget
""", ''),
         ('min(cfg["solver"]["max_iterations"], 55) if (has_static or problem.no > 1) else cfg["solver"]["max_iterations"]',
          '''(min(cfg["solver"]["max_iterations"], 55)
                                                    if (has_static or problem.no > 1) and not cfg["solver"].get("allow_full_maxiter", False)
                                                    else cfg["solver"].get("max_iterations", 100))'''),
         ('''        if accepted:
            reason = 'budget_candidate' if budget_candidate else 'escape_candidate' if escape_candidate else ""''',
          '''        if homotopy is not None:
            homotopy['nominal_slsqp_success'] = bool(accepted and success and not budget_candidate and not escape_candidate)
            nominal_x = x0 if best is None else best[0]
            nominal_guarded = problem.evaluate(nominal_x)
            if (homotopy_guard(nominal_x, nominal_guarded) and
                    (not accepted or nominal_guarded['objective'] < value['objective'])):
                value = nominal_guarded
                controls, slack = value['controls'], value['slack']
                accepted, success = True, False
                escape_candidate = not budget_candidate
                homotopy['selected'] = 'nominal_guarded'
                raw_violation = self._violation(value, base, future_only)
            if best_alternative is not None:
                label, alternative_x, alternative = best_alternative
                polish_deadline = min(perf_counter()+.06, start+budget) if budget is not None else perf_counter()+.06
                competitive = alternative['objective'] <= 1.10*seed_value['objective']
                safer_seed = (alternative['weighted_risk_cost']+alternative['slack_cost'] <
                              seed_value['weighted_risk_cost']+seed_value['slack_cost'])
                winner = alternative
                polished_winner = False
                if (competitive or safer_seed) and polish_deadline-perf_counter() >= .005:
                    homotopy['polish_attempted'] = True

                    def evaluate_alternative(x):
                        nonlocal winner
                        if perf_counter() >= polish_deadline:
                            raise StaticSolveBudgetExceeded('alternative polish deadline')
                        candidate = problem.evaluate(x)
                        if candidate['objective'] < winner['objective'] and homotopy_guard(x, candidate):
                            winner = candidate
                        return candidate

                    try:
                        polished = minimize(lambda x: evaluate_alternative(x)['objective'], alternative_x,
                                            method='SLSQP', jac=lambda x: evaluate_alternative(x)['gradient'],
                                            bounds=bounds, constraints=constraints,
                                            options={'maxiter': 12, 'ftol': solve_ftol})
                        iterations += int(polished.nit)
                        if np.isfinite(polished.x).all() and np.isfinite(polished.fun):
                            polished_value = problem.evaluate(polished.x)
                            if (homotopy_guard(polished.x, polished_value) and
                                    polished_value['objective'] <= winner['objective']):
                                winner = polished_value
                                polished_winner = bool(polished.success)
                                homotopy['polish_success'] = polished_winner
                    except StaticSolveBudgetExceeded:
                        pass
                if not accepted or winner['objective'] < value['objective']:
                    value = winner
                    controls, slack = value['controls'], value['slack']
                    accepted, success = True, polished_winner
                    budget_candidate, escape_candidate = False, not polished_winner
                    homotopy['selected'] = label
                    if polished_winner:
                        status = int(polished.status)
                    raw_violation = self._violation(value, base, future_only)
                    message = f'homotopy {label}; {message}'
            homotopy['selected_slsqp_success'] = bool(accepted and success and not budget_candidate and not escape_candidate)
        if accepted:
            reason = 'budget_candidate' if budget_candidate else 'escape_candidate' if escape_candidate else ""'''),
         ("        value['terminal_seed_used'] = terminal_seed_used",
          """        value['terminal_seed_used'] = terminal_seed_used
        if homotopy is not None:
            value['homotopy'] = homotopy"""))


def adapt_ros():
    p = SRC/ROS
    edit(p/'core.py',
         ('def prediction_solve_budget(maximum, deadline, ros):',
          'def prediction_solve_budget(maximum, deadline, ros, *, rtf=1.):'),
         ('if not finite(maximum, deadline, ros) or maximum <= 0:',
          'if not finite(maximum, deadline, ros, rtf) or maximum <= 0 or rtf <= 0:'),
         ('return min(maximum, .085, available) if available >= .005 else None',
          'return min(maximum, available / rtf) if available / rtf >= .005 else None'),
         ("    fixed_frame: str = 'world'\n", "    fixed_frame: str = 'world'\n    plan_steps: int = 3\n"),
         ('    warm_started: bool = None\n',
          '''    warm_started: bool = None
    solver_success: bool = None
    solver_elapsed: float = None
    cost_terms: tuple = ()
    sigma_end: tuple = ()
    clearance_end: tuple = ()
    theta_end: tuple = ()
    homotopy: dict = None
'''),
         ('not 1 <= plan_steps <= 3', 'not 1 <= plan_steps <= 10'))
    edit(p/'srm_shadow.py',
         ("                'risk_cost': result.components['risk_cost'],",
          '''                'risk_cost': result.components['risk_cost'],
                'total_cost': result.components['objective'],
                'goal_cost': result.components['goal_cost'],
                'control_cost': result.components['control_cost'],
                'weighted_risk_cost': result.components['weighted_risk_cost'],
                'slack_cost': result.components['slack_cost'],
                'dynamic_slack_cost': result.components['dynamic_slack_cost'],
                'static_slack_cost': result.components['static_slack_cost'],
                # Terminal values per dynamic obstacle, in request order.
                'sigma_end': result.context.sigma[:, -1].tolist() if result.context is not None else [],
                'theta_end': result.context.theta[:, -1].tolist() if result.context is not None else [],
                'clearance_end': result.components['clearance'][:, -1].tolist(),'''))
    edit(p/'srm_shadow.py',
         ("                'violation': result.violation}",
          "                'homotopy': result.components.get('homotopy'),\n"
          "                'violation': result.violation}"))
    edit(p/'worker.py',
         ('result.controls[:3]', 'result.controls[:request.plan_steps]'),
         ("out['controls'][:3]", "out['controls'][:request.plan_steps]"),
         ("        risk_cost=float(out['risk_cost']), theta=", '''        solver_success=out['solver_success'], solver_elapsed=out['solve_seconds'],
        cost_terms=tuple((key, float(out[key])) for key in (
            'total_cost', 'goal_cost', 'control_cost', 'weighted_risk_cost', 'slack_cost',
            'dynamic_slack_cost', 'static_slack_cost')),
        sigma_end=tuple(out['sigma_end']), clearance_end=tuple(out['clearance_end']),
        theta_end=tuple(out['theta_end']),
        homotopy=out.get('homotopy'),
        risk_cost=float(out['risk_cost']), theta=''' ))
    edit(p/'lidar_scene.py',
         ("def scene_for_state(scene, received, state_stamp, ros, steady, expected_q, fixed_frame='world'):",
          "def scene_for_state(scene, received, state_stamp, ros, steady, expected_q, fixed_frame='world', *, steady_age=.3):"),
         ('steady-received < .3', 'steady-received < steady_age'))
    edit(p/'lidar_obstacle_bridge.py',
         ("        super().__init__('lidar_obstacle_bridge')",
          "        super().__init__('lidar_obstacle_bridge')\n        self.get_logger().info(f'Experiment lidar source: {Path(__file__).resolve()}')"))
    edit(p/'node.py',
         ("        if abs(float(model['dt']) - 0.1) > 1e-9:\n"
          "            raise ValueError('R0 expects Stage 1 model dt=0.1')",
          "        if model['dt'] not in (.1, .2):\n"
          "            raise ValueError('Experiment expects model dt=0.1 or 0.2')"),
         ('        solve_budget = float(self.get_parameter(\'solve_budget\').value)',
          '''        self.get_logger().info(f'Experiment controller source: {Path(__file__).resolve()}')
        # Time-scale pacing for the isolated simulator. Optional offsets keep
        # the production state-age (sim s) and position-error (m) by default.
        self.experiment_rtf = float(os.environ.get('CASTOR_EXP_RTF', '1.0'))
        self.lidar_steady_age = float(os.environ.get('CASTOR_EXP_LIDAR_STEADY_AGE', '0.3'))
        state_age = float(os.environ.get('CASTOR_EXP_STATE_AGE', '0.1'))
        position_error = float(os.environ.get('CASTOR_EXP_POS_ERR', '0.15'))
        if not all(math.isfinite(v) and v > 0 for v in (
                self.experiment_rtf, self.lidar_steady_age, state_age, position_error)):
            raise ValueError('invalid experimental RTF or age/position limits')
        plan_steps = int(os.environ.get('CASTOR_EXP_PLAN_STEPS', '3'))
        solve_budget = float(self.get_parameter('solve_budget').value)'''),
         ("not 0 < solve_budget <= .15:\n            raise ValueError('solve_budget must be in (0, 0.15] seconds')",
          "not 0 < solve_budget <= 10.:\n            raise ValueError('solve_budget must be in (0, 10] seconds')"),
         ('expiry_margin=0., command_step=.05, plan_steps=3, solve_budget=solve_budget)',
          '''expiry_margin=0., command_step=.05, plan_steps=plan_steps,
                                     solve_budget=solve_budget, state_age=state_age,
                                     position_error=position_error)'''),
         ('self.worker = SolverWorker(str(root), solver=stage4_solve, config_digest=config_digest,',
          '''self.worker = SolverWorker(str(root), timeout=solve_budget + .25,
                                       solver=stage4_solve, config_digest=config_digest,'''),
         ('return scene_for_state(value, received, stamp, ros, steady, self.lidar_acceleration_std, SafeMPC._fixed_frame(self))',
          '''return scene_for_state(value, received, stamp, ros, steady, self.lidar_acceleration_std,
                               SafeMPC._fixed_frame(self), steady_age=self.lidar_steady_age)'''),
         ("return 0 <= steady-received < .3 and value['stamp']",
          "return 0 <= steady-received < self.lidar_steady_age and value['stamp']"),
         ('self.lidar_scene[1]+.3 if lidar', 'self.lidar_scene[1]+self.lidar_steady_age if lidar'),
         ('                solve_reserve = min(0.05, max(0.0, getattr(self, \'_last_solve_elapsed\', 0.0)))\n'
          '                active = self.supervisor.plan',
           '''                minimum_reserve = .25 if self.supervisor.plan_steps > 3 else .05
                solve_reserve = max(minimum_reserve, 1.5 * self.experiment_rtf * self._last_solve_elapsed + .02)
                active = self.supervisor.plan
                if (self.supervisor.plan_steps > 3 and active is not None and
                        ros + .1 + solve_reserve < self.supervisor.plan_end(active)):
                    # Keep executing the verified prefix until a replacement
                    # needs to start. Reserve the next lease plus solve time.
                    return'''),
         ('                    solve_budget = prediction_solve_budget(solve_budget, prediction_deadline, ros)',
          '''                    plan_deadline = state.stamp + self.supervisor.plan_steps * self.supervisor.dt
                    solve_budget = prediction_solve_budget(
                        solve_budget, min(plan_deadline, prediction_deadline), ros, rtf=self.experiment_rtf)'''),
         ('                if ros + 0.1 + solve_reserve > prediction_deadline + 1e-10:',
          '''                # The previous solve estimates when to replace an active plan.
                # Real-time coarse-step retries must remain schedulable after a slow solve.
                preflight_reserve = min(.05, solve_reserve) if self.supervisor.dt == .2 else solve_reserve
                if ros + 0.1 + preflight_reserve > prediction_deadline + 1e-10:'''),
         ('            if request is not None:\n                if SafeMPC._srm_enabled(self):',
          '            if request is not None:\n                request = replace(request, plan_steps=self.supervisor.plan_steps)\n'
          '                if SafeMPC._srm_enabled(self):'),
         ('controls=((0.,0.),)*3', 'controls=((0.,0.),)*sup.plan_steps'),
         ('    def _publish_plan_handoff(self, result, ros, steady, accepted, was_nonzero):',
          '''    def _pace_stopped_handoff(self, result, ros, steady):
        """Use the unplayed prefix after a slow solve, within its original expiry."""
        sup = self.supervisor
        state = sup.state
        original = result.request.state
        if (sup.plan_steps <= 3 or result.request.stamp_basis != 'lidar_scan' or
                ros - original.stamp < sup.dt or max(abs(original.v), abs(state.v)) >= .05):
            return result
        from mpc.constraints import project_controls
        from .srm_shadow import recheck_remaining_plan
        try:
            obstacles, static, deadline, _ = self._scene_for_state(state.stamp, ros, steady)
            # Reuse the current online speed bounds when applying the existing
            # feasibility projection to the re-timed prefix.
            base = self.r3_config['base']
            speed_config = replace(base, limits={**base.limits, 'speed': sup.speed})
            controls = tuple(map(tuple, project_controls(result.controls, state.v, speed_config)))
            end = min(sup.plan_end(result), deadline)
            if ros + .1 > end:
                return result
            request = replace(result.request, state=state, prediction_deadline=end,
                              static_obstacles=static)
            paced = replace(result, request=request, controls=controls, a=controls[0][0], omega=controls[0][1])
            check = recheck_remaining_plan(
                paced, state, ros, end, obstacles, self.r3_config, sup.speed[1],
                allowed_stamp_basis='lidar_scan', expected_acceleration_std=self.lidar_acceleration_std,
                static_obstacles=static, fixed_frame=SafeMPC._fixed_frame(self))
            if check['safe']:
                self.trace.emit('paced_stopped_handoff', ros=ros, steady=steady,
                                plan_id=request.plan_id, execution_stamp=state.stamp, expires=end,
                                controls=controls, min_margin=check['min_margin'])
                return paced
        except (KeyError, TypeError, ValueError, ArithmeticError, LinAlgError):
            pass
        return result

    def _publish_plan_handoff(self, result, ros, steady, accepted, was_nonzero):'''),
         ('        SafeMPC._publish_plan_handoff(self, result, ros, steady, accepted, was_nonzero)\n'
          '        SafeMPC._emit_result_trace(self, result, ros, steady, accepted)',
          '''        if accepted:
            self.supervisor.plan = SafeMPC._pace_stopped_handoff(self, result, ros, steady)
        handoff = self.supervisor.plan if accepted else result
        SafeMPC._publish_plan_handoff(self, handoff, ros, steady, accepted, was_nonzero)
        SafeMPC._emit_result_trace(self, result, ros, steady, accepted)'''),
         ('                        success=result.success, solver_accepted=result.accepted, accepted=accepted,',
          '''                        success=result.success, solver_success=result.solver_success,
                        solver_elapsed=result.solver_elapsed, solver_accepted=result.accepted, accepted=accepted,'''),
         ('                        theta=result.theta, fallback_reason=result.fallback_reason,',
          '''                        theta=result.theta, fallback_reason=result.fallback_reason,
                        sigma_end=result.sigma_end, clearance_end=result.clearance_end, theta_end=result.theta_end,'''),
         ("                        iterations=result.iterations, warm_started=result.warm_started,",
          """                        iterations=result.iterations, warm_started=result.warm_started,
                        homotopy=result.homotopy,"""),
         ('                        predicted=result.predicted if all(all(math.isfinite(v) for v in row) for row in result.predicted) else ())',
          '''                        predicted=result.predicted if all(all(math.isfinite(v) for v in row) for row in result.predicted) else (),
                        **dict(result.cost_terms))'''),
         ("                self.trace.emit('scene_changed_stop', ros=ros, steady=steady, reason=str(exc))",
          """                self.trace.emit('scene_changed_stop', ros=ros, steady=steady,
                                plan_id=result.request.plan_id, reason=str(exc))
                SafeMPC._emit_result_trace(self, result, ros, steady, False)"""),
         ("                                plan_id=result.request.plan_id)\n                result = None\n        if result is not None:",
          """                                plan_id=result.request.plan_id)
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
                result = None
        if result is not None:"""),
         ("            self.trace.emit('worker_recovery_wait', ros=ros, steady=steady, plan_id=result.request.plan_id)",
          """            self.trace.emit('worker_recovery_wait', ros=ros, steady=steady, plan_id=result.request.plan_id)
            SafeMPC._emit_result_trace(self, result, ros, steady, False)"""),
         ('        if result is None or (must_stop and unsafe):\n',
          '        if result is None or (must_stop and unsafe):\n'
          '            if result is not None:\n                SafeMPC._emit_result_trace(self, result, ros, steady, False)\n'),
         ("                            reason=self.supervisor.reason, prediction_deadline=result.request.prediction_deadline)\n",
          "                            reason=self.supervisor.reason, prediction_deadline=result.request.prediction_deadline)\n"
          "            SafeMPC._emit_result_trace(self, result, ros, steady, False)\n"),
         ("                                retained_expires=self.supervisor.plan_end(old), status=result.status,\n                                first_step_slack=result.first_step_slack)\n                return True",
          """                                retained_expires=self.supervisor.plan_end(old), status=result.status,
                                first_step_slack=result.first_step_slack)
                SafeMPC._emit_result_trace(self, result, ros, steady, False)
                return True"""))


def adapt_launches():
    share = OVERLAY/'share'/GAZEBO
    mark = OVERLAY/'share/ament_index/resource_index/packages'/GAZEBO
    mark.parent.mkdir(parents=True, exist_ok=True)
    mark.touch()
    for name in ('package.xml', 'config', 'maps', 'worlds'):
        link(share/name, ROOT/GAZEBO/name)
    (share/'gazebo_clock.yaml').write_text('/gazebo:\n  ros__parameters:\n    publish_rate: 1000.0\n')
    # Include the installed lease plugin via the original overlay.
    edit(share/'launch/r1_isolated.launch.py',
         ("    plugin = str(Path(get_package_prefix('sa_srm_mpc_gazebo')) / 'lib') + os.pathsep + os.environ.get('GAZEBO_PLUGIN_PATH', '')",
          "    plugin = os.environ['CASTOR_EXP_GAZEBO_PLUGIN_PATH'] + os.pathsep + os.environ.get('GAZEBO_PLUGIN_PATH', '')"),
         ("    ours = Path(get_package_share_directory('sa_srm_mpc_ros'))",
          "    clock_config = Path(__file__).resolve().parents[1]/'gazebo_clock.yaml'"),
         ("'params_file': str(ours / 'config/gazebo_clock.yaml')", "'params_file': str(clock_config)"),
         ("TimerAction(period=4.,", "TimerAction(period=4./float(os.environ['CASTOR_EXP_RTF']),"),
         ('get_package_prefix, get_package_share_directory', 'get_package_share_directory'))
    edit(share/'launch/wall_dynamic.launch.py',
         ('from pathlib import Path\n', 'import os\nfrom pathlib import Path\n'),
         ('TimerAction(period=2.,', "TimerAction(period=2./float(os.environ['CASTOR_EXP_RTF']),"))
    # The reference wall launch also looks for scene scripts under stage1_root.
    # Resolve those read-only via each horizon directory, as in Round 59.


def build_configs():
    worlds = OUT/'worlds'
    worlds.mkdir(exist_ok=True)
    original = (ROOT/GAZEBO/'worlds/scene1.world').read_text()
    for name, rate in (('scene1_rtf05.world', 500.0), ('scene1_slow.world', 200.0),
                       ('scene1_rtf10.world', 1000.0)):
        (worlds/name).write_text(replace(original, [
            ('<real_time_update_rate>1000.0</real_time_update_rate>',
             f'<real_time_update_rate>{rate}</real_time_update_rate>')]))
    configs = [Optimization(n, .1, f'horizon_{n}', trial_profile(n)) for n in HORIZONS]
    for setup in (*configs, *OPTIMIZATIONS.values()):
        steps, dt = setup.steps, setup.dt
        dest = OUT/'horizon_configs'/setup.config_dir
        dest.mkdir(parents=True, exist_ok=True)
        for name in ('mpc', 'environment', 'prediction', 'risk', GAZEBO, ROS, 'settings.py'):
            link(dest/name, ROOT/name)
        link(dest/'integration', Path('../../experiment_src/integration'))
        for name in ('config.yaml', 'integration_config.yaml', 'prediction_config.yaml'):
            config = yaml.safe_load((ROOT/name).read_text())
            if config['model']['dt'] != .1:
                raise ValueError(f'Unexpected dt in {name}')
            config['model'].update(horizon=steps, dt=dt)
            if name == 'integration_config.yaml':
                config['solver'].update(escape_solve_budget=5., allow_full_maxiter=True)
                if setup.multiseed:
                    config['solver']['homotopy_multiseed'] = True
            (dest/name).write_text(yaml.safe_dump(config, sort_keys=False))
        lidar = yaml.safe_load((ROOT/GAZEBO/'config/lidar_wall_dynamic.yaml').read_text())
        if lidar['bridge']['acceleration_std'] != .4:
            raise ValueError('Expected lidar acceleration_std of 0.40 m/s²')
        lidar['bridge'].update(horizon=steps, sample_period=dt,
                              max_observation_age=setup.profile.max_observation_age_s)
        (dest/'lidar_config.yaml').write_text(yaml.safe_dump(lidar, sort_keys=False))


def write_patch(name, pairs):
    with (OUT/name).open('w') as output:
        for src, dest in pairs:
            cmd = ['diff', '-ru', '-x', '__pycache__', '-x', '*.pyc', str(src.relative_to(ROOT)),
                   str(dest.relative_to(ROOT))]
            result = subprocess.run(cmd, cwd=ROOT, stdout=output)
            if result.returncode not in (0, 1):
                result.check_returncode()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--verify', action='store_true', help='Verify protected files and tracked Git state only')
    args = parser.parse_args()
    provenance(prepare=not args.verify)
    if not args.verify:
        for src, dest in TREES:
            copy_tree(src, dest)
        adapt_solver()
        adapt_ros()
        adapt_launches()
        build_configs()
        write_patch('experimental_diff.patch', TREES[:2])
        write_patch('launch_diff.patch', TREES[2:])
        provenance(prepare=False)


if __name__ == '__main__':
    main()
