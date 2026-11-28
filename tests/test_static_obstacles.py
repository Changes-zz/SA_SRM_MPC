"""Hard static constraints, including their control sensitivities."""
import numpy as np
import pytest
from types import SimpleNamespace

from integration.evaluation import CycleProblem, static_segment_clearance
from integration.settings import load_config
from integration.solver import IntegratedSolver, static_plan_violation


def test_static_constraint_jacobian_matches_finite_difference():
    cfg = load_config()
    n = cfg['base'].model['horizon']
    problem = CycleProblem([0., 0., .2, .3], [3., 1.], [0., 0.], None,
                           cfg, [[1.2, .7, .2], [-.5, 1., .3]])
    x = np.r_[np.tile([.02, .1], n), np.full(2*n, .01)]
    value = problem.evaluate(x)
    eps = 1e-6
    numerical = np.column_stack([(problem.evaluate(x + np.eye(len(x))[i]*eps)['constraint'] -
                                  problem.evaluate(x - np.eye(len(x))[i]*eps)['constraint'])/(2*eps)
                                 for i in range(len(x))])
    np.testing.assert_allclose(value['constraint_jac'], numerical, atol=1e-7)
    assert value['constraint'].shape == (2*n,)


def test_static_constraint_enforced_even_without_dynamic_obstacles():
    cfg = load_config()
    solver = IntegratedSolver(cfg)
    # Already inside the hard static exclusion region: the immutable first
    # Euler position cannot be repaired by a future control.
    result = solver.solve([0., 0., 0., 0.], [2., 0.], [0., 0.], [],
                          np.random.default_rng(1), static_obstacles=[[.2, 0., .2]])
    assert not result.accepted
    assert result.violation > 0


def test_static_obstacle_validation():
    cfg = load_config()
    with pytest.raises(ValueError):
        CycleProblem([0., 0., 0., 0.], [1., 0.], [0., 0.], None, cfg, [[0., 0., -1.]])


def test_static_constraint_checks_between_discrete_positions():
    cfg = load_config()
    cfg['loss']['robot_radius'] = .01
    cfg['safety']['d_min'] = 0.
    n = cfg['base'].model['horizon']
    problem = CycleProblem([0., 0., 0., 1.], [2., 0.], [0., 0.], None, cfg, [[.05, 0., .01]])
    value = problem.evaluate(np.zeros(3*n))
    assert value['states'][0, 0] == 0. and value['states'][1, 0] == .1
    assert value['constraint'][0] > 0
    clearance = static_segment_clearance(value['states'], problem.static_obstacles, .01, 0.)
    assert clearance[0, 0] == pytest.approx(-.02)


def test_solver_rejects_knot_safe_plan_crossing_static_between_steps(monkeypatch):
    cfg = load_config()
    cfg['loss']['robot_radius'] = .01
    cfg['safety']['d_min'] = 0.
    n = cfg['base'].model['horizon']
    candidate = np.zeros(3*n)
    monkeypatch.setattr('integration.solver.minimize',
                        lambda *a, **kw: SimpleNamespace(success=True, status=0, message='', nit=1,
                                                          x=candidate, fun=1.))
    solver = IntegratedSolver(cfg)
    result = solver.solve([0., 0., 0., 1.], [2., 0.], [0., 0.], [], np.random.default_rng(1),
                          static_obstacles=[[.05, 0., .01]])
    assert not result.accepted
    assert result.fallback_reason == 'static_segment_guard'


def test_static_budget_timeout_falls_back_without_accepting_plan():
    cfg = load_config()
    cfg['solver']['static_solve_budget'] = 1e-12
    solver = IntegratedSolver(cfg)
    result = solver.solve([0., 0., 0., .1], [2., 0.], [0., 0.], [], np.random.default_rng(1),
                          static_obstacles=[[1., 1., .2]])
    assert not result.accepted
    assert result.fallback_reason == 'static_solve_budget'
    assert result.controls[0, 0] < 0


def test_static_budget_reuses_old_seed_only_for_next_optimization():
    cfg = load_config()
    cfg['solver']['static_solve_budget'] = 1e-12
    solver = IntegratedSolver(cfg)
    n = cfg['base'].model['horizon']
    prior = np.tile([.2, .1], (n, 1))
    solver.seed_solver._last_controls = prior.copy()
    result = solver.solve([0., 0., 0., .1], [2., 0.], [0., 0.], [], np.random.default_rng(1),
                          static_obstacles=[[1., 1., .2]])
    assert result.warm_started and not result.accepted
    assert result.fallback_reason == 'static_solve_budget'
    assert result.controls[0, 0] < 0
    np.testing.assert_array_equal(solver.seed_solver._last_controls, prior)


def test_small_static_slack_residual_is_repaired_before_acceptance(monkeypatch):
    cfg = load_config()
    n = cfg['base'].model['horizon']
    depth = .3 + .2 + .1 + .005 - .603
    candidate = np.r_[np.zeros(2*n), np.full(n, depth - 2e-5)]
    monkeypatch.setattr('integration.solver.minimize',
                        lambda *a, **kw: SimpleNamespace(success=True, status=0, message='', nit=1,
                                                          x=candidate, fun=1.))
    result = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [],
                                        np.random.default_rng(1), static_obstacles=[[.603, 0., .2]])
    assert result.raw_violation == pytest.approx(2e-5)
    assert result.accepted
    assert np.min(result.components['static_slack']) >= depth - 1e-12
    assert result.violation <= cfg['solver']['constraint_tolerance']


def test_large_raw_constraint_violation_is_not_repaired(monkeypatch):
    cfg = load_config()
    n = cfg['base'].model['horizon']
    candidate = np.r_[np.zeros(2*n), np.zeros(n)]
    monkeypatch.setattr('integration.solver.minimize',
                        lambda *a, **kw: SimpleNamespace(success=True, status=0, message='', nit=1,
                                                          x=candidate, fun=1.))
    result = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [],
                                        np.random.default_rng(1), static_obstacles=[[.603, 0., .2]])
    assert not result.accepted
    assert result.raw_violation > 1e-4


def test_static_plan_near_and_far_clearance_are_checked_separately():
    # Each value is distance beyond the full 0.1 m margin.
    assert static_plan_violation([[.01, .02, .03, -.05]], .1, .02) == 0.
    assert static_plan_violation([[.01, -.001, .03, .1]], .1, .02) == pytest.approx(.001)
    assert static_plan_violation([[.01, .02, .03, -.09]], .1, .02) == pytest.approx(.01)


def test_lidar_soft_margin_escape_and_hard_floor_rejection():
    from integration.solver import IntegratedSolver, static_escape_violation
    from sa_srm_mpc_ros.srm_shadow import static_remaining_plan_safe, recheck_remaining_plan
    from sa_srm_mpc_ros.core import Supervisor, State, Result
    from dataclasses import replace
    cfg=load_config()
    cfg['solver']['static_solve_budget']=None
    obstacle=((.59,0.,.2),)
    for seed in range(10):
        result=IntegratedSolver(cfg).solve([0.,0.,np.pi,0.],[-2.,0.],[0.,0.],[],np.random.default_rng(seed),
                                           static_obstacles=obstacle,static_escape=True)
        assert result.accepted and result.solver_success and result.status == 0
        gaps=np.linalg.norm(result.states[:4,:2]-np.array(obstacle[0][:2]),axis=1)-.5
        assert np.all(np.diff(gaps)>=-1e-9) and gaps[-1]>gaps[0]
        assert static_escape_violation(result.states,obstacle,.3,.1,.02) <= 1e-9
    sup=Supervisor(plan_steps=3,state_age=.2,expiry_margin=0.)
    sup.observe_clock(10.,20.); sup.set_state(State(10.,20.,0.,0.,np.pi,0.))
    req=replace(sup.request(10.,20.,(-2.,0.)),static_obstacles=obstacle,prediction_deadline=10.3,stamp_basis='lidar_scan')
    plan=Result(req,True,True,0.,0.,.01,controls=tuple(map(tuple,result.controls[:3])),predicted=tuple(map(tuple,result.states)))
    assert static_remaining_plan_safe(plan,sup.state,10.01,sup.plan_end(plan),obstacle,cfg)
    assert recheck_remaining_plan(plan,sup.state,10.01,sup.plan_end(plan),(),cfg,1.,allowed_stamp_basis='lidar_scan',static_obstacles=obstacle)['safe']
    hard=((.515,0.,.2),)
    rejected=IntegratedSolver(cfg).solve([0.,0.,np.pi,0.],[-2.,0.],[0.,0.],[],np.random.default_rng(1),
                                           static_obstacles=hard,static_escape=True)
    assert not rejected.accepted
    assert not static_remaining_plan_safe(plan,sup.state,10.01,sup.plan_end(plan),hard,cfg)


@pytest.mark.parametrize("angle", [45, 60, 65])
def test_lidar_rotates_away_before_departure_from_soft_margin(angle):
    from integration.solver import IntegratedSolver, static_escape_violation
    from mpc.robot_dynamics import step
    cfg=load_config(); cfg['solver']['static_solve_budget']=None
    obstacle=((.59,0.,.2),)
    solver=IntegratedSolver(cfg)
    state=np.array([0.,0.,np.deg2rad(angle),0.])
    gaps=[]
    for cycle in range(12):
        result=solver.solve(state,[-2.,1.],[0.,0.],[],np.random.default_rng(1),
                            static_obstacles=obstacle,static_escape=True)
        assert result.accepted and result.solver_success and result.status == 0
        assert static_escape_violation(result.states,obstacle,.3,.1,.02) <= 1e-9
        if cycle == 0:
            assert np.min(np.linalg.norm(result.states[:4,:2]-np.array(obstacle[0][:2]),axis=1)) >= .59-.002-1e-6
            assert result.states[3,2] > state[2]
        gaps.append(np.linalg.norm(state[:2]-np.array(obstacle[0][:2]))-.5)
        state=step(state,result.controls[0],.1)
    assert min(gaps) >= .09-.002-1e-9
    assert np.linalg.norm(state[:2]-np.array(obstacle[0][:2]))-.5 > .10


def test_lidar_gap_at_soft_margin_and_rotation_guard():
    from integration.solver import static_escape_violation
    obs=np.array([[.59,0.,.2]])
    # A stationary robot turning away is permitted; turning toward the obstacle is not.
    turning=np.array([[0.,0.,angle,0.] for angle in (.8,.95,1.10,1.25)])
    assert static_escape_violation(turning,obs,.3,.1,.02) == 0.
    turning[:,2]=(.8,.65,.5,.35)
    assert static_escape_violation(turning,obs,.3,.1,.02) > 0.
    assert static_escape_violation(np.array([[0.,0.,.8,0.]]*4),np.array([[.515,0.,.2]]),.3,.1,.02) > 0.

@pytest.mark.parametrize('surface_gap', [.100, .1005, .10099, .1011])
def test_lidar_static_margin_seam_is_feasible(surface_gap):
    from integration.solver import IntegratedSolver
    cfg=load_config();cfg['solver']['static_solve_budget']=None
    r=IntegratedSolver(cfg).solve([0.,0.,np.pi,0.],[-2.,0.],[0.,0.],[],np.random.default_rng(1),
                                 static_obstacles=((.5+surface_gap,0.,.2),),static_escape=True)
    assert r.solver_success and r.accepted


def test_lidar_goal_saddle_turns_and_reaches_goal():
    from integration.solver import IntegratedSolver
    from mpc.robot_dynamics import step
    cfg=load_config(); cfg['solver']['static_solve_budget']=None
    state=np.array([0.,0.,np.deg2rad(150),0.]); goal=np.array([.12,0.])
    solver=IntegratedSolver(cfg)
    solver.seed_solver._last_controls=np.zeros((cfg['base'].model['horizon'],2))
    for cycle in range(50):
        result=solver.solve(state,goal,[0.,0.],[],np.random.default_rng(1),static_escape=True)
        assert result.accepted and result.solver_success
        if cycle == 0:
            assert result.controls[0,1] < -.5
        state=step(state,result.controls[0],.1)
        if np.linalg.norm(state[:2]-goal) < .05:
            break
    else:
        pytest.fail('goal not reached in 5 seconds')


def test_unreachable_static_obstacles_are_pruned_from_slsqp_without_changing_solution():
    from integration.solver import IntegratedSolver
    cfg = load_config()
    cfg['base'].limits['speed'][1] = .4
    cfg['solver']['static_solve_budget'] = None
    near = ((.7, .6, .2),)
    far = ((5.0, 5.0, .5), (-4.0, 3.0, .5), (0.0, -3.5, .5))
    dims = []
    from unittest.mock import patch
    import integration.solver as isol
    orig_min = isol.minimize
    def record_dim(fun, x0, **kwargs):
        dims.append(len(x0))
        return orig_min(fun, x0, **kwargs)
    with patch('integration.solver.minimize', side_effect=record_dim):
        res_near = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [2., 0.], [0., 0.], [],
                                               np.random.default_rng(1), static_obstacles=near)
        res_both = IntegratedSolver(cfg).solve([0., 0., 0., 0.], [2., 0.], [0., 0.], [],
                                               np.random.default_rng(1), static_obstacles=near + far)
    n = cfg['base'].model['horizon']
    assert dims == [3 * n, 3 * n]
    assert res_near.accepted and res_both.accepted
    np.testing.assert_allclose(res_near.controls, res_both.controls, atol=1e-10)
