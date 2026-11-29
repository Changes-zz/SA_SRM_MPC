from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import pytest
from integration.settings import load_config
from integration.solver import IntegratedSolver, escape_better_than_braking
from tests.test_integration_math import setup_problem


def test_escape_guard_requires_improvement_and_continuous_physical_gap_for_every_obstacle():
    n = 5
    context = SimpleNamespace(mean_states=np.zeros((1, n, 4)))
    context.mean_states[0, :, 0] = .7
    braking = np.zeros((n+1, 4))
    escape = braking.copy()
    escape[2:, 0] = [-.02, -.04, -.06, -.08]
    clearance = np.full((1, n), .8)
    assert escape_better_than_braking(escape, braking, context, clearance, .5, .02, .1)
    assert not escape_better_than_braking(braking, braking, context, clearance, .5, .02, .1)
    context.mean_states[0, :, 0] = .51
    assert not escape_better_than_braking(escape, braking, context, clearance, .5, .02, .1)
    context.mean_states = np.zeros((2, n, 4))
    context.mean_states[0, :, 0] = .7
    context.mean_states[1, :, 0] = -.7
    assert not escape_better_than_braking(escape, braking, context, np.full((2, n), .8), .5, .02, .1)


def test_online_budget_stops_dynamic_solve_and_preserves_previous_warm_seed():
    cfg = load_config()
    n = cfg['model']['horizon']
    pred = {'mean_states': np.tile([4., 0., 0., 0.], (n, 1)),
            'cov_states': np.tile(np.eye(4)[None, :, :] * .001, (n, 1, 1))}
    solver = IntegratedSolver(cfg)
    solver.seed_solver._last_controls = np.tile([0., .1], (n, 1))
    solver.last_slack = np.zeros((1, n))
    with patch('integration.solver.perf_counter', side_effect=[0., 1., 1.]):
        out = solver.solve([0., 0., 0., .2], [4., 0.], [0., 0.], [pred],
                           np.random.default_rng(2), online_budget=.1)
    assert not out.accepted and out.fallback_reason == 'dynamic_solve_budget'
    assert out.warm_started and solver.seed_solver._last_controls is not None


def test_multiple_dynamic_obstacles_use_relaxed_convergence_without_affecting_single():
    cfg, context, _, _ = setup_problem()
    prediction = {'mean_states': context.mean_states[0], 'cov_states': context.cov_states[0]}
    options = []
    def capture(*args, **kwargs):
        options.append(kwargs['options'])
        raise RuntimeError('capture options')
    with patch('integration.solver.minimize', side_effect=capture):
        for obstacles in ([prediction], [prediction, prediction]):
            IntegratedSolver(cfg).solve([0., 0., 0., .2], [4., 0.], [0., 0.],
                                        obstacles, np.random.default_rng(2))
    assert options[0]['ftol'] == cfg['solver']['ftol']
    assert options[1]['ftol'] == 1e-4 and options[1]['maxiter'] == 55


def test_solver_uses_fixed_risk_context_and_warm_start():
    cfg, context, _, _ = setup_problem()
    prediction = {"mean_states": context.mean_states[0], "cov_states": context.cov_states[0]}
    solver = IntegratedSolver(cfg)
    rng = np.random.default_rng(17)
    first = solver.solve([0, 0, 0, .2], [4, 0], [0, 0], [prediction], rng)
    assert first.accepted, first.message
    assert not first.warm_started and solver.context_preparations == 1
    second = solver.solve(first.states[1], [4, 0], first.controls[0], [prediction], rng)
    assert second.accepted and second.warm_started
    assert solver.context_preparations == 2
    assert first.violation < 1e-10 and second.violation < 1e-10
    assert first.components["risk_cost"] > 0
    assert not np.array_equal(first.context.samples, second.context.samples)


def test_risk_weight_can_change_control_decision_with_identical_samples():
    cfg, context, _, _ = setup_problem()
    p = {"mean_states": context.mean_states[0], "cov_states": context.cov_states[0]}
    low, high = deepcopy(cfg), deepcopy(cfg)
    low["risk"]["weight"], high["risk"]["weight"] = 0., 20.
    a = IntegratedSolver(low).solve([0, 0, 0, .2], [4, 0], [0, 0], [p], np.random.default_rng(17))
    b = IntegratedSolver(high).solve([0, 0, 0, .2], [4, 0], [0, 0], [p], np.random.default_rng(17))
    assert a.accepted and b.accepted
    np.testing.assert_array_equal(a.context.samples, b.context.samples)
    np.testing.assert_array_equal(a.context.weights, b.context.weights)
    assert np.max(np.abs(a.controls-b.controls)) > 1e-3


@pytest.mark.parametrize("failure", ["status", "nonfinite", "exception"])
def test_solver_failure_brakes_without_reusing_failed_warm_start(failure):
    cfg = load_config()
    solver = IntegratedSolver(cfg)
    n = cfg["model"]["horizon"]
    fake = SimpleNamespace(x=np.zeros(2*n), fun=0., success=False, status=9, message="fixture", nit=1)
    if failure == "nonfinite":
        fake.fun = np.nan
    kwargs = {"side_effect": RuntimeError("fixture")} if failure == "exception" else {"return_value": fake}
    with patch("integration.solver.minimize", **kwargs):
        result = solver.solve([0, 0, 0, .5], [4, 0], [.2, 0], [], np.random.default_rng(2))
    assert not result.accepted
    np.testing.assert_allclose(result.controls[0], [-1, 0])
    assert result.states[-1, 3] == 0
    assert solver.seed_solver._last_controls is None
    assert result.violation < 1e-12


def test_experimental_status8_keeps_convergence_status_and_requires_no_worse_feasible_candidate():
    cfg = load_config()
    cfg['solver']['accept_status8'] = True
    def status8(fun, x0, **kwargs):
        return SimpleNamespace(x=x0.copy(), fun=fun(x0), success=False, status=8,
                               message='line search', nit=1)
    with patch('integration.solver.minimize', side_effect=status8):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [], np.random.default_rng(2))
    assert out.accepted and not out.solver_success and out.status == 8
    def worse(fun, x0, **kwargs):
        x = x0.copy()
        x[1] = 1.5
        return SimpleNamespace(x=x, fun=fun(x), success=False, status=8, message='line search', nit=1)
    with patch('integration.solver.minimize', side_effect=worse):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [], np.random.default_rng(2))
    assert not out.accepted
    def infeasible(fun, x0, **kwargs):
        x = x0.copy()
        x[0] = 10.
        return SimpleNamespace(x=x, fun=fun(x), success=False, status=8, message='line search', nit=1)
    with patch('integration.solver.minimize', side_effect=infeasible):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [], np.random.default_rng(2))
    assert not out.accepted
    n = cfg['model']['horizon']
    near = {'mean_states': np.tile([.5, 0., 0., 0.], (n, 1)),
            'cov_states': np.repeat((np.eye(4)*.0001)[None], n, axis=0)}
    with patch('integration.solver.minimize', side_effect=status8):
        out = IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [near], np.random.default_rng(2))
    assert not out.accepted and out.fallback_reason == 'first_step_mean_gap_guard'


def test_experimental_directional_seed_only_for_cold_near_obstacle():
    cfg = load_config()
    cfg['solver']['directional_seed'] = True
    n = cfg['model']['horizon']
    cov = np.repeat((np.eye(4)*.0001)[None], n, axis=0)
    def observed_seed(x):
        initial = []
        def fail(fun, x0, **kwargs):
            initial.append(x0.copy())
            raise RuntimeError('fixture')
        pred = {'mean_states': np.tile([x, 0., 0., 0.], (n, 1)), 'cov_states': cov}
        with patch('integration.solver.minimize', side_effect=fail):
            IntegratedSolver(cfg).solve([0, 0, 0, .2], [4, 0], [0, 0], [pred], np.random.default_rng(2))
        return initial[0][:2*n].reshape(n, 2)
    assert np.allclose(observed_seed(.9)[:10, 1], .5)
    assert np.allclose(observed_seed(4.)[:, 1], 0.)


def test_wall_and_dynamic_solver_convergence_respects_residual_repair_limit():
    cfg,context,_,_=setup_problem()
    prediction={'mean_states':context.mean_states[0],'cov_states':context.cov_states[0]}
    options=[]
    def capture(*args,**kwargs):
        options.append(kwargs['options'])
        raise RuntimeError('capture')
    with patch('integration.solver.minimize',side_effect=capture):
        IntegratedSolver(cfg).solve([0.,0.,0.,.2],[4.,0.],[0.,0.],
            [prediction],np.random.default_rng(2),static_obstacles=[[0.,2.,.5]],static_escape=True)
    assert options[0]['ftol']<=1e-5


def test_stopped_crossing_seed_can_leave_future_collision_path_without_bypassing_guards():
    cfg=load_config();cfg['base'].limits['speed'][1]=.4
    n=cfg['model']['horizon'];predictions=[]
    for q in ([-.9,1.2,.25,0.],[1.6,3.3,-.25,0.]):
        means=np.tile(q,(n,1));means[:,:2]+=np.arange(1,n+1)[:,None]*.1*np.asarray(q[2:])
        predictions.append({'mean_states':means,'cov_states':np.tile(np.eye(4)*.003,(n,1,1))})
    # A replay of a stopped vehicle below a returning crossing cylinder.
    captured=[]
    def capture(fun,x0,**kwargs):
        captured.append(x0.copy())
        raise RuntimeError('inspect seed')
    with patch('integration.solver.minimize',side_effect=capture):
        out=IntegratedSolver(cfg).solve([-.14,.738,.295,0.],[0.,4.],[0.,0.],
            predictions,np.random.default_rng(2),static_escape=True,static_obstacles=[[-2.,0.,.5]])
    from mpc.robot_dynamics import rollout
    seed=captured[0][:2*n].reshape(n,2)
    path=rollout(np.array([-.14,.738,.295,0.]),seed,.1)
    assert np.linalg.norm(path[-1,:2]-path[0,:2])>.3
    assert not out.accepted and out.fallback_reason=='solver_failure'
    # Seed selection never makes an exceptional/failed solve executable.
    np.testing.assert_allclose(out.controls[0],[0.,0.])


def test_lidar_safety_slack_cannot_hide_future_nominal_collision():
    cfg=load_config();cfg['base'].limits['speed'][1]=.4;n=cfg['model']['horizon']
    pred={'mean_states':np.tile([.7,0.,0.,0.],(n,1)),
          'cov_states':np.tile(np.eye(4)*.003,(n,1,1))}
    from mpc.robot_dynamics import rollout
    def collision(fun,x0,**kwargs):
        x=x0.copy();u=np.zeros((n,2));u[:4,0]=1.;x[:2*n]=u.ravel()
        path=rollout(np.array([0.,0.,0.,0.]),u,.1)
        # Online slack is now eliminated: a collision cannot be hidden by
        # adding a free slack variable. The retained distance floor must fail.
        if len(x)>2*n:
            x[2*n:]=np.maximum(.9-np.linalg.norm(path[1:,:2]-[.7,0.],axis=1),0.)
        return SimpleNamespace(x=x,fun=fun(x),success=True,status=0,message='fixture',nit=1)
    with patch('integration.solver.minimize',side_effect=collision):
        out=IntegratedSolver(cfg).solve([0.,0.,0.,0.],[4.,0.],[0.,0.],
            [pred],np.random.default_rng(2),static_escape=True)
    assert not out.accepted
    assert out.raw_violation > .02
    assert out.fallback_reason=='solver_failure'


def test_low_covariance_escape_window_still_requires_improvement_over_braking():
    cfg=load_config();cfg['base'].limits['speed'][1]=.4;n=cfg['model']['horizon']
    means=np.tile([.7,0.,.25,0.],(n,1));means[:,0]+=.25*.1*np.arange(1,n+1)
    pred={'mean_states':means,'cov_states':np.tile(np.eye(4)*1e-10,(n,1,1))}
    def unchanged(fun,x0,**kwargs):
        return SimpleNamespace(x=x0.copy(),fun=fun(x0),success=True,status=0,message='fixture',nit=1)
    with patch('integration.solver.minimize',side_effect=unchanged):
        out=IntegratedSolver(cfg).solve([0.,0.,0.,0.],[-4.,0.],[0.,0.],
            [pred],np.random.default_rng(2),static_escape=True)
    assert not out.accepted
    # The immutable first step now activates escape instead of making the NLP
    # impossible. A stationary/turning plan still cannot bypass the independent
    # escape-versus-braking check merely by spending nominal-margin slack.
    assert out.raw_violation == pytest.approx(0.)
    assert out.fallback_reason == 'first_step_slack_guard'
    assert out.slack[0, 0] > cfg['safety']['first_step_slack_limit']

def test_full_horizon_reserve_rejects_far_future_intrusion():
    cfg=load_config();cfg['base'].limits['speed'][1]=.4;n=cfg['model']['horizon']
    # The target approaches a stationary robot only beyond the executable
    # prefix. Its later .25 m surface gap exceeds the .1 m nominal floor,
    # but not the old whole-horizon .1 + .3*(.4+.25) reserve.
    means=np.tile([.75,0.,-.25,0.],(n,1));means[:3,0]=2.
    pred={'mean_states':means,'cov_states':np.tile(np.eye(4)*1e-10,(n,1,1))}
    def waiting(fun,x0,**kwargs):
        x=x0.copy();x[:2*n]=0.
        return SimpleNamespace(x=x,fun=fun(x),success=True,status=0,message='fixture',nit=1)
    with patch('integration.solver.minimize',side_effect=waiting):
        out=IntegratedSolver(cfg).solve([0.,0.,0.,0.],[-4.,0.],[0.,0.],
            [pred],np.random.default_rng(2),static_escape=True)
    assert not out.accepted
    assert out.raw_violation > .02


def test_dynamic_soft_margin_escape_allows_validated_exit_and_blocks_hard_floor():
    cfg = load_config()
    cfg['base'].limits['speed'][1] = .4
    n = cfg['model']['horizon']
    # Obstacle approaches a stationary robot laterally at k=1 (gap=0.065 m,
    # within d_min=0.1 and above hard floor=0.02); braking collides, accelerating forward escapes.
    means = np.tile([0.0, 0.58, 0.0, -0.15], (n, 1))
    means[:, 1] += -0.15 * 0.1 * np.arange(1, n + 1)
    pred = {'mean_states': means, 'cov_states': np.tile(np.eye(4) * 1e-4, (n, 1, 1))}
    out = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [4., 0.], [0., 0.],
                                      [pred], np.random.default_rng(2), static_escape=True)
    assert out.accepted and out.violation <= cfg['solver']['constraint_tolerance']
    # Closer than first_step_min_surface_gap (0.02 m) must still be rejected.
    too_close = {'mean_states': np.tile([0.0, 0.51, 0.0, 0.0], (n, 1)),
                 'cov_states': np.tile(np.eye(4) * 1e-4, (n, 1, 1))}
    rejected = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [4., 0.], [0., 0.],
                                           [too_close], np.random.default_rng(2), static_escape=True)
    assert not rejected.accepted


def test_escape_candidate_accepts_feasible_best_on_status8_without_faking_convergence():
    cfg = load_config()
    cfg['base'].limits['speed'][1] = .4
    n = cfg['model']['horizon']
    means = np.tile([0.0, 0.58, 0.0, -0.15], (n, 1))
    means[:, 1] += -0.15 * 0.1 * np.arange(1, n + 1)
    pred = {'mean_states': means, 'cov_states': np.tile(np.eye(4) * 1e-4, (n, 1, 1))}
    def status8_after_eval(fun, x0, **kwargs):
        fun(x0)
        infeasible = x0.copy()
        infeasible[2*n:] = 0.
        return SimpleNamespace(x=infeasible, fun=fun(infeasible), success=False, status=8,
                               message='Positive directional derivative for linesearch', nit=5)
    with patch('integration.solver.minimize', side_effect=status8_after_eval):
        out = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [4., 0.], [0., 0.],
                                          [pred], np.random.default_rng(2), static_escape=True)
    assert out.accepted and not out.solver_success and out.status == 8
    assert out.fallback_reason == 'escape_candidate'
    assert out.violation <= cfg['solver']['constraint_tolerance']
