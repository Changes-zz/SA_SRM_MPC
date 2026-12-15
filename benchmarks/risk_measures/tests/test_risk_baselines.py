"""Checks for the primitives implemented so far; not a controller acceptance suite."""
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.optimize import minimize_scalar
from scipy.special import ndtri

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from risk_baselines import groot2021, hakobyan2019, zhu2019


def numerical_gradient(function, point):
    step = 1e-6
    return np.array([(function(point + step * e) - function(point - step * e)) / (2 * step)
                     for e in np.eye(2)])


def test_zhu_constraint_and_potential_gradients():
    p = np.array([0.8, 0.7])
    mean = np.array([0.15, -0.1])
    cov = np.array([[0.08, 0.015], [0.015, 0.02]])
    margin, grad = zhu2019.margin_and_gradient(p, mean, cov, .5)
    direction = (p - mean) / np.linalg.norm(p - mean)
    expected = np.linalg.norm(p - mean) - .5 - ndtri(.97) * np.sqrt(direction @ cov @ direction)
    assert margin == pytest.approx(expected, abs=1e-10)
    assert np.allclose(grad, numerical_gradient(lambda x: zhu2019.margin_and_gradient(x, mean, cov, .5)[0], p), atol=1e-4, rtol=1e-3)
    value, grad = zhu2019.potential_and_gradient(p, mean, .5)
    assert value > 0
    assert np.allclose(grad, numerical_gradient(lambda x: zhu2019.potential_and_gradient(x, mean, .5)[0], p), atol=1e-4, rtol=1e-3)


@pytest.mark.parametrize('alpha', [0.5, 0.9, 0.95, 0.99])
def test_empirical_cvar_matches_rockafellar_uryasev(alpha):
    from scipy.optimize import linprog
    rng = np.random.default_rng(241)
    for _ in range(5):
        losses = rng.uniform(0., 1., 64)
        f = lambda z: z + np.maximum(losses - z, 0.).mean() / (1. - alpha)
        result = minimize_scalar(f, bounds=(0., 1.), method='bounded', options={'xatol': 1e-14})
        assert hakobyan2019.empirical_cvar(losses, alpha) == pytest.approx(result.fun, abs=1e-7)
        # The epigraph LP supplies a high-accuracy independent check at the
        # nonsmooth quantile, where bounded scalar minimization loses precision.
        c = np.r_[1., np.full(len(losses), 1./((1-alpha)*len(losses)))]
        A = np.column_stack((-np.ones(len(losses)), -np.eye(len(losses))))
        lp = linprog(c, A_ub=A, b_ub=-losses, bounds=[(None, None)] + [(0., None)]*len(losses), method='highs')
        assert lp.success
        assert hakobyan2019.empirical_cvar(losses, alpha) == pytest.approx(lp.fun, abs=1e-11)


def test_cvar_constraint_gradient():
    rng = np.random.default_rng(54)
    samples = rng.normal([.2, .1], .12, size=(64, 2))
    p = np.array([.62, .23])
    margin, grad = hakobyan2019.margin_and_gradient(p, samples, .5)
    assert np.isfinite(margin)
    assert np.allclose(grad, numerical_gradient(lambda x: hakobyan2019.margin_and_gradient(x, samples, .5)[0], p), atol=1e-4, rtol=1e-3)


def test_outer_shell_cannot_preserve_closest_samples_for_every_exterior_point():
    samples = np.random.default_rng(1).normal(size=(53050, 2))
    radii = np.linalg.norm(samples, axis=1)
    keep = np.argsort(radii)[-2653:]
    removed = np.argsort(radii)[26500]
    position = samples[removed].copy()
    assert np.linalg.norm(position) > 0
    assert np.argmin(np.linalg.norm(samples - position, axis=1)) == removed
    assert removed not in keep


def test_scenario_polygon_clipping():
    rng = np.random.default_rng(78)
    angles = rng.uniform(0, 2 * np.pi, 150)
    normals = np.column_stack((np.cos(angles), np.sin(angles)))
    bounds = rng.uniform(0.5, 2, 150)
    poly = groot2021.clipped_polygon(np.zeros(2), 3., normals, bounds)
    assert len(poly) >= 3
    assert np.all(normals @ poly.T <= bounds[:, None] + 1e-10)
    # Membership in the polygon is equivalent to the original half-spaces.
    edges = np.roll(poly, -1, axis=0) - poly
    points = rng.uniform(-3, 3, size=(10000, 2))
    rel = points[:, None, :] - poly[None, :, :]
    cross = edges[None, :, 0] * rel[:, :, 1] - edges[None, :, 1] * rel[:, :, 0]
    assert np.array_equal(np.all(cross >= -1e-10, axis=1),
                          np.all(points @ normals.T <= bounds + 1e-10, axis=1))


def test_scenario_sample_bound_and_exact_hybrid():
    from scipy.special import logsumexp
    n = groot2021.compute_scenario_sample_size(.0111, 1e-6, 20, 50)
    assert n <= 53050
    assert groot2021.scenario_log_bound(n, .0111, 20, 50) <= np.log(1e-6)
    assert groot2021.scenario_log_bound(n-1, .0111, 20, 50) > np.log(1e-6)
    batch = groot2021.ScenarioBatch()
    assert 2600 <= len(batch.indices) <= 2700
    for factor in (np.eye(2), np.array([[.3, 0.], [.08, .2]])):
        for point in (np.array([0.1, 0.2]), np.array([4., 0.]), np.array([6., 3.])):
            world = factor @ point
            idx, used_shell = batch.closest(world, np.zeros(2), factor)
            squared = np.sum((batch.full @ factor.T-world)**2, axis=1)
            full = np.argpartition(squared, 199)[:200]
            assert set(idx) == set(full)
            if np.linalg.norm(point) < batch.cut:
                assert not used_shell
            a, b, poly, empty, _ = batch.polygon(world, np.zeros(2), factor, .5)
            assert np.isfinite(a).all() and np.isfinite(b).all()
            assert empty or np.all(a @ poly.T <= b[:, None] + 1e-8)


def test_scenario_active_halfspaces_preserve_polygon():
    rng = np.random.default_rng(18)
    angles = rng.uniform(0, 2*np.pi, 150)
    a = np.column_stack((np.cos(angles), np.sin(angles)))
    b = rng.uniform(.5, 2., 150)
    polygon, active = groot2021.prune_halfspaces(np.zeros(2), 3., a, b)
    assert len(active) > 0
    reduced = groot2021.clipped_polygon(np.zeros(2), 3., a[active], b[active])
    points = rng.uniform(-3, 3, (10000, 2))
    assert np.array_equal(np.all(points @ a.T <= b + 1e-9, axis=1),
                          np.all(points @ a[active].T <= b[active] + 1e-9, axis=1))
    assert np.all(a @ polygon.T <= b[:, None] + 1e-9)
    assert np.all(a @ reduced.T <= b[:, None] + 1e-9)


def test_dr_margin_gradient_and_boundary():
    from risk_baselines import hakobyan2023 as dr
    cov = np.array([[.09, .012], [.012, .025]])
    mu = np.array([.1, -.2])
    for point in (np.array([2., 1.]), np.array([.5, -.1])):
        value, grad = dr.margin_and_gradient(point, mu, cov, .5)
        num = numerical_gradient(lambda x: dr.margin_and_gradient(x, mu, cov, .5)[0], point)
        assert np.isfinite(value) and np.allclose(grad, num, atol=1e-4, rtol=1e-3)
    eig, Q = np.linalg.eigh(cov)
    a = np.sqrt(19*eig)
    direction = np.array([.6, .8])
    edge = mu + Q @ (a*direction)
    normal = Q @ (direction/a)
    normal /= np.linalg.norm(normal)
    below, gb = dr.ellipse_distance_and_gradient(edge-1e-7*normal, mu, cov)
    above, ga = dr.ellipse_distance_and_gradient(edge+1e-7*normal, mu, cov)
    assert abs(below) < 2e-7 and abs(above) < 2e-7
    assert np.allclose(gb, ga, atol=1e-5)
    assert np.allclose(ga, normal, atol=1e-5)


def test_dr_degenerate_covariance_and_axes():
    from risk_baselines import hakobyan2023 as dr
    for cov in (np.zeros((2, 2)), np.diag([0., .1]), np.diag([.02, .1])):
        for point in (np.array([0., 0.]), np.array([0., 2.]), np.array([2., 0.])):
            distance, gradient = dr.ellipse_distance_and_gradient(point, np.zeros(2), cov)
            assert np.isfinite(distance) and np.isfinite(gradient).all()
            assert np.isfinite(dr.dr_risk_map_value(point, np.zeros(2), cov, .5))


def test_dr_sdp_schur_complement():
    from scipy.optimize import minimize
    from risk_baselines import hakobyan2023 as dr
    rng = np.random.default_rng(11)
    alpha, theta = .95, .1
    for _ in range(5):
        scales = rng.uniform(.2, .8, 2)
        point = rng.uniform(2., 4., 2)
        def objective(x):
            L = np.array([[np.exp(x[0]), 0.], [x[1], np.exp(x[2])]])
            G = L @ L.T
            lam = np.linalg.eigvalsh(G)[-1] + np.exp(x[3])
            gamma = x[4:6]
            try:
                inv = np.linalg.inv(lam*np.eye(2)-G)
                tau = gamma @ np.linalg.solve(G, gamma)
                ep = gamma @ inv @ gamma
                tr = lam**2 * np.sum(scales**2 * np.diag(inv))
                z = (gamma-point) @ np.linalg.solve(G+np.eye(2), gamma-point) - tau - point@point
                return z + (tau + ep + tr + lam*(theta**2 - scales@scales))/(1-alpha)
            except np.linalg.LinAlgError:
                return 1e100
        with np.errstate(over='ignore', invalid='ignore', divide='ignore'):
            result = min((minimize(objective, rng.normal(0, .15, 6), method='BFGS',
                                   options={'maxiter': 2000, 'gtol': 1e-7}) for _ in range(3)), key=lambda x: x.fun)
        distance, _ = dr.ellipse_distance_and_gradient(point, np.zeros(2), np.diag(scales**2), alpha)
        expected = -max(0., max(0., distance)-theta/np.sqrt(1-alpha))**2
        assert result.fun == pytest.approx(expected, abs=1e-4)


@pytest.mark.parametrize('root', ['Zhu2019_CC_MPC', 'Groot2021_S_MPCC', 'Hakobyan2019_CVaR_MPC', 'Hakobyan2023_DR_MPC', 'Hakobyan2023_DR_MPC_a80'])
def test_full_control_gradient(root):
    from risk_baselines.repo import settings, evaluation
    from risk_baselines.common_solver import BaselineIntegratedSolver, BaselineCycleProblem
    directory = Path(__file__).resolve().parents[1] / 'mpc_roots' / root
    cfg = settings.load_config(directory / 'integration_config.yaml')
    n = cfg['model']['horizon']
    means = np.tile([.9, .5, .0, .0], (n, 1))
    cov = np.tile(np.diag([.015, .01, .005, .005]), (n, 1, 1))
    prediction = {'mean_states': means, 'cov_states': cov}
    solver = BaselineIntegratedSolver(cfg)
    context = solver.prepare_context([prediction], np.random.default_rng(42))
    state = np.array([0., 0., .1, .4])
    controls = np.tile([.02, .04], (n, 1)).ravel()
    trajectory = evaluation.rollout_sensitivities(state, controls.reshape(n, 2), .1)[0][1:]
    problem = BaselineCycleProblem(state, [2., 0.], [0., 0.], context, cfg,
        static_obstacles=[[1., 1.2, .2]], linearization=trajectory, scenario_batch=solver.batch)
    actual = problem.evaluate(controls)['gradient']
    step = 1e-6
    num = np.empty_like(controls)
    for i in range(len(controls)):
        e = np.zeros_like(controls); e[i] = step
        num[i] = (problem.evaluate(controls+e)['objective']-problem.evaluate(controls-e)['objective'])/(2*step)
    assert np.allclose(actual, num, atol=1e-4, rtol=1e-3), np.max(np.abs(actual-num))


@pytest.mark.parametrize('root', ['SA_SRM_MPC', 'Zhu2019_CC_MPC', 'Groot2021_S_MPCC', 'Hakobyan2019_CVaR_MPC', 'Hakobyan2023_DR_MPC', 'Hakobyan2023_DR_MPC_a80'])
def test_shadow_engine_subprocess(root):
    import os, json, subprocess
    repo = Path(__file__).resolve().parents[3]
    root_path = Path(__file__).resolve().parents[1] / 'mpc_roots' / root
    env = dict(os.environ, PYTHONPATH=str(repo / 'sa_srm_mpc_ros'))
    result = subprocess.run([sys.executable, str(Path(__file__).with_name('shadow_probe.py')), str(root_path)],
                            env=env, cwd=repo, text=True, capture_output=True, check=True)
    rows = json.loads(result.stdout)
    assert len(rows) == 10
    assert all(r['accepted'] and r['finite'] and r['shape'] == [20, 21, 2, 2] for r in rows), rows
    mean = np.mean([r['elapsed'] for r in rows])
    print(f'{root} mean solve = {mean*1000:.2f} ms')
    assert mean < .05


def test_frozen_ab1_config_unchanged():
    import yaml
    benchmark = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((benchmark/'configs/AB1_synergy_mid/integration_config.yaml').read_text())
    built = yaml.safe_load((benchmark/'mpc_roots/SA_SRM_MPC/integration_config.yaml').read_text())
    assert built == config
    assert config['risk']['weight'] == .6
    assert config['safety']['d_min'] == .06
    assert config['safety']['delta'] == .3
    assert config['loss']['d_safe'] == .65


BASELINE_ROOTS = ['Zhu2019_CC_MPC', 'Groot2021_S_MPCC', 'Hakobyan2019_CVaR_MPC',
                  'Hakobyan2023_DR_MPC', 'Hakobyan2023_DR_MPC_a80']


def _baseline_solver_for_test(root):
    from risk_baselines.repo import settings
    from risk_baselines.common_solver import BaselineIntegratedSolver
    directory = Path(__file__).resolve().parents[1] / 'mpc_roots' / root
    return BaselineIntegratedSolver(settings.load_config(directory / 'integration_config.yaml'))


def _distant_prediction(solver):
    n = solver.config['model']['horizon']
    return {'mean_states': np.tile([4., 4., 0., 0.], (n, 1)),
            'cov_states': np.tile(np.diag([.01, .01, .01, .01]), (n, 1, 1))}


@pytest.mark.parametrize('root', BASELINE_ROOTS)
def test_near_wall_escape_seed_and_guarded_fallback(root, monkeypatch):
    from types import SimpleNamespace
    from risk_baselines import common_solver
    solver = _baseline_solver_for_test(root)
    n = solver.config['model']['horizon']
    monkeypatch.setattr(solver.seed_solver, '_initial_guess', lambda state, goal: (np.zeros((n, 2)), False))
    monkeypatch.setattr(common_solver, 'perf_counter', lambda: 1.)
    seen = []
    def failed_minimize(fun, x0, **kwargs):
        seen.append(np.asarray(x0).copy())
        return SimpleNamespace(x=np.asarray(x0), success=False, status=8, message='forced failure', nit=1)
    monkeypatch.setattr(common_solver, 'minimize', failed_minimize)
    wall = np.array([[0., .54, .2]])
    result = solver.solve([0., 0., np.pi/2, 0.], [0., 2.], [0., 0.],
                          [_distant_prediction(solver)], np.random.default_rng(3),
                          static_obstacles=wall, static_escape=True)
    assert result.components['static_seed_priority']
    assert result.components['preset_candidates_evaluated'] == 13
    assert seen and abs(seen[0][1]) == pytest.approx(1.5)
    assert result.accepted and not result.solver_success and result.fallback_reason == 'escape_candidate'
    assert common_solver.upstream_solver.static_escape_violation(result.states, wall, .3, .06, .02) <= 1e-6


@pytest.mark.parametrize('root', BASELINE_ROOTS)
def test_near_goal_terminal_alignment_seed(root, monkeypatch):
    from types import SimpleNamespace
    from risk_baselines import common_solver
    solver = _baseline_solver_for_test(root)
    n = solver.config['model']['horizon']
    monkeypatch.setattr(solver.seed_solver, '_initial_guess', lambda state, goal: (np.zeros((n, 2)), False))
    monkeypatch.setattr(common_solver, 'perf_counter', lambda: 1.)
    seen = []
    def failed_minimize(fun, x0, **kwargs):
        seen.append(np.asarray(x0).copy())
        return SimpleNamespace(x=np.asarray(x0), success=False, status=8, message='forced failure', nit=1)
    monkeypatch.setattr(common_solver, 'minimize', failed_minimize)
    state, goal = np.array([0., 0., np.pi, 0.]), np.array([.4, 0.])
    expected = common_solver.upstream_solver.terminal_alignment_seed(state, goal, solver.config['base']).ravel()
    result = solver.solve(state, goal, [0., 0.], [_distant_prediction(solver)], np.random.default_rng(5),
                          static_escape=True)
    assert result.components['terminal_seed_used']
    assert result.components['preset_candidates_evaluated'] == 14
    assert seen and np.allclose(seen[0], expected)
    assert result.accepted and result.fallback_reason == 'escape_candidate'


def test_scenario_setup_budget_fails_closed(monkeypatch):
    from risk_baselines import common_solver
    solver = _baseline_solver_for_test('Groot2021_S_MPCC')
    clock = [0.]
    monkeypatch.setattr(common_solver, 'perf_counter', lambda: clock[0])
    polygon = solver.batch.polygon
    def exhaust_budget(*args, **kwargs):
        result = polygon(*args, **kwargs)
        clock[0] = 1.
        return result
    monkeypatch.setattr(solver.batch, 'polygon', exhaust_budget)
    result = solver.solve([0., 0., 0., 0.], [2., 0.], [0., 0.], [_distant_prediction(solver)],
                          np.random.default_rng(6), static_escape=True, online_budget=.05)
    assert not result.accepted and not result.solver_success
    assert result.fallback_reason == 'scenario_setup_budget'
    assert result.components['scenario_setup_budget_exceeded']
    assert result.context.sigma.shape == (1, 20)


def test_static_roi_and_solver_tolerances(monkeypatch):
    from types import SimpleNamespace
    from risk_baselines import common_solver
    solver = _baseline_solver_for_test('Zhu2019_CC_MPC')
    n = solver.config['model']['horizon']
    monkeypatch.setattr(solver.seed_solver, '_initial_guess', lambda state, goal: (np.zeros((n, 2)), False))
    captured = []
    def fake_minimize(fun, x0, **kwargs):
        captured.append(kwargs['options'])
        return SimpleNamespace(x=np.asarray(x0), success=True, status=0, message='ok', nit=1)
    monkeypatch.setattr(common_solver, 'minimize', fake_minimize)
    result = solver.solve([0., 0., 0., 0.], [2., 0.], [0., 0.], [_distant_prediction(solver)],
                          np.random.default_rng(8), static_obstacles=[[100., 0., .2]])
    assert result.components['static_obstacle_count'] == 0
    assert result.components['solve_ftol'] == pytest.approx(1e-5)
    assert captured[0]['maxiter'] == 55


def test_large_heading_error_turn_seed(monkeypatch):
    from types import SimpleNamespace
    from risk_baselines import common_solver
    solver = _baseline_solver_for_test('Zhu2019_CC_MPC')
    n = solver.config['model']['horizon']
    monkeypatch.setattr(solver.seed_solver, '_initial_guess', lambda state, goal: (np.zeros((n, 2)), False))
    seen = []
    def fake_minimize(fun, x0, **kwargs):
        seen.append(np.asarray(x0))
        return SimpleNamespace(x=np.asarray(x0), success=True, status=0, message='ok', nit=1)
    monkeypatch.setattr(common_solver, 'minimize', fake_minimize)
    result = solver.solve([0., 0., np.pi, 0.], [2., 0.], [0., 0.], [], np.random.default_rng(9),
                          static_escape=True)
    assert result.components['goal_turn_seed_used']
    assert abs(seen[0][1]) == pytest.approx(1.5)
    assert result.accepted

@pytest.mark.parametrize('name', ['SA_SRM_MPC', *BASELINE_ROOTS, 'SRM_Fixed_Low', 'SRM_Fixed_High', 'SA_SRM_NoClosing'])
def test_all_roots_shadow_smoke(name):
    import os
    import subprocess
    repo = Path(__file__).resolve().parents[3]
    root = repo / 'benchmarks/risk_measures/mpc_roots' / name
    code = '''from pathlib import Path
import sys
from sa_srm_mpc_ros.worker import _preload_stage4
engine = _preload_stage4(Path(sys.argv[1]))
print(engine.config['risk']['theta_min'], engine.config['risk']['theta_max'], engine.config['loss']['kappa'])
'''
    env = dict(os.environ, PYTHONPATH=f"{root}:{repo / 'sa_srm_mpc_ros'}:{repo}", OPENBLAS_NUM_THREADS='1')
    result = subprocess.run([sys.executable, '-c', code, str(root)], cwd=root,
                            env=env, text=True, capture_output=True, check=True)
    if name in ('SRM_Fixed_Low', 'SRM_Fixed_High', 'SA_SRM_NoClosing'):
        assert tuple(map(float, result.stdout.split())) == {
            'SRM_Fixed_Low': (0., 0., 1.), 'SRM_Fixed_High': (5., 5., 1.),
            'SA_SRM_NoClosing': (0., 5., 0.)}[name]

@pytest.mark.parametrize('method', ['zhu2019', 'groot2021', 'hakobyan2019', 'hakobyan2023', 'hakobyan2023_a80', 'srm'])
def test_recheck_uses_method_specific_directional_margin(method):
    from dataclasses import replace
    from integration.settings import load_config
    from sa_srm_mpc_ros.core import Result, State, Supervisor
    from sa_srm_mpc_ros.srm_shadow import recheck_remaining_plan
    from build_mpc_roots import BASELINES
    cfg = load_config()
    cfg['filter']['acceleration_std'] = 0.
    cov = np.diag([.04, .25, 0., 0.])
    obs = {'id': 'a', 'frame': 'world', 'stamp': 10., 'valid_until': 11.,
           'stamp_basis': 'gazebo_world_update', 'valid': True, 'radius': .2,
           'acceleration_std': 0., 'forecast_dt': cfg['model']['dt'],
           'mean': [3., 0., 0., 0.], 'covariance': cov.tolist()}
    sup = Supervisor(plan_steps=3, state_age=.2, expiry_margin=0.)
    sup.observe_clock(10., 20.)
    state = State(10., 20., 0., 0., 0., 0.)
    sup.set_state(state)
    req = replace(sup.request(10., 20., (4., 0.)), obstacles=(obs,), prediction_deadline=11.)
    plan = Result(req, True, True, 0., 0., .01, controls=((0., 0.),)*3)
    options = {v['method'] + ('_a80' if v.get('alpha') == .8 else ''): v for v in BASELINES.values()}
    if method != 'srm': cfg['baseline'] = options[method]
    proof = recheck_remaining_plan(plan, state, 10., 10.1, (obs,), cfg, .25)
    radius = cfg['loss']['robot_radius'] + .2
    if method == 'srm': margin = cfg['safety']['d_min'] + np.sqrt(-2*np.log(cfg['safety']['delta']))*.5
    elif method == 'zhu2019': margin = ndtri(.97)*.2
    elif method == 'groot2021': margin = np.sqrt(-2*np.log(.0111))*.2
    elif method == 'hakobyan2019': margin = np.exp(-ndtri(.95)**2/2)/np.sqrt(2*np.pi)/.05*.2
    else:
        opt = options[method]; alpha = opt['alpha']
        margin = np.sqrt(alpha/(1-alpha))*.2 + opt['theta']/(1-alpha) + opt['r_s']
    assert proof['min_margin'] == pytest.approx(3. - radius - max(cfg['safety']['first_step_min_surface_gap'], margin))
    if method != 'srm':
        cfg['safety']['delta'] = .01
        assert recheck_remaining_plan(plan, state, 10., 10.1, (obs,), cfg, .25)['min_margin'] == pytest.approx(proof['min_margin'])


def test_infeasible_low_objective_seed_keeps_guarded_budget_iterate(monkeypatch):
    from integration.settings import load_config
    import integration.solver as solver_module

    cfg = load_config()
    monkeypatch.setattr(solver_module, 'perf_counter', lambda: 1.)
    state, goal = [0., 0., 0., 0.], [3., 0.]
    optimum = solver_module.IntegratedSolver(cfg).solve(
        state, goal, [0., 0.], [], np.random.default_rng(2), static_escape=True)
    assert optimum.accepted
    candidate = optimum.controls.copy()
    seed = candidate.copy()
    seed[0, 0] = cfg['base'].limits['acceleration'][1] + .01
    solver = solver_module.IntegratedSolver(cfg)
    monkeypatch.setattr(solver.seed_solver, '_initial_guess', lambda state, goal: (seed.copy(), False))

    def exhaust(fun, x0, **kwargs):
        candidate_x = x0.copy()
        candidate_x[:candidate.size] = candidate.ravel()
        assert x0[0] > kwargs['bounds'].ub[0]
        assert fun(x0) < fun(candidate_x)
        raise solver_module.StaticSolveBudgetExceeded('forced budget exhaustion')

    monkeypatch.setattr(solver_module, 'minimize', exhaust)
    result = solver.solve(state, goal, [0., 0.], [], np.random.default_rng(2), static_escape=True)
    assert result.accepted is True
    assert result.fallback_reason == 'budget_candidate'
    assert result.violation <= cfg['solver']['constraint_tolerance']
    np.testing.assert_allclose(result.controls, candidate, atol=1e-6)


def test_unreachable_dynamic_reserve_falls_back_when_braking_would_collide():
    from integration.settings import load_config
    from integration.solver import IntegratedSolver
    from mpc.robot_dynamics import rollout

    cfg = load_config()
    cfg['base'].limits['speed'][1] = .28
    n, dt = cfg['model']['horizon'], cfg['model']['dt']
    times = np.arange(1, n + 1) * dt
    obstacle_x = -.95 + .35 * times
    prediction = {'mean_states': np.column_stack((obstacle_x, np.zeros(n),
                                                  np.full(n, .35), np.zeros(n))),
                  'cov_states': np.tile(np.diag([.0001] * 4), (n, 1, 1))}
    radius = cfg['loss']['robot_radius'] + .2
    brake_gap = np.min(np.abs(obstacle_x)) - radius
    hard_gap = cfg['safety']['first_step_min_surface_gap']
    reserve = max(cfg['safety']['d_min'], hard_gap) + 3 * dt * (.28 + .35)
    # Even maximum straight-line displacement cannot maintain the reserve at
    # the last prediction step, while braking ends in a collision.
    fastest = np.zeros((n, 2))
    fastest[:3, 0] = [1., 1., .8]
    path = rollout(np.zeros(4), fastest, dt)
    escape_gap = np.min(np.abs(path[1:, 0] - obstacle_x)) - radius
    assert abs(obstacle_x[0]) - radius >= hard_gap
    assert brake_gap < cfg['safety']['d_min']
    assert escape_gap >= cfg['safety']['d_min'] and escape_gap > brake_gap + .05
    assert abs(path[-1, 0] - obstacle_x[-1]) - radius < reserve
    result = IntegratedSolver(cfg).solve(
        [0., 0., 0., 0.], [4., 0.], [0., 0.], [prediction],
        np.random.default_rng(3), static_escape=True, obstacle_radii=[.2])
    assert result.accepted is True
    assert result.controls[0, 0] > .1
