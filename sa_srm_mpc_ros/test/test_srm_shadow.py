from pathlib import Path

import numpy as np
import pytest

from integration.settings import load_config
from prediction.kalman_filter import transition_matrix, acceleration_process_covariance
from risk.monte_carlo import prepare_risk_context, evaluate_candidate
from sa_srm_mpc_ros.srm_shadow import ShadowEngine, align_prediction, recheck_remaining_plan
from sa_srm_mpc_ros.core import Result, State, Supervisor


ROOT = Path(__file__).resolve().parents[2]


def distribution():
    return {'id': 'obstacle', 'frame': 'world', 'stamp': 10., 'valid_until': 10.3,
            'valid': True, 'acceleration_std': .05, 'forecast_dt': .1,
            'mean': [1., 2., .5, -.2], 'covariance': np.eye(4).tolist()}


def test_alignment_uses_four_dimensional_posterior_and_elapsed_time():
    cfg = load_config(ROOT/'integration_config.yaml')
    actual = align_prediction(distribution(), 10.05, cfg)
    first = transition_matrix(.1) @ transition_matrix(.05) @ np.array(distribution()['mean'])
    np.testing.assert_allclose(actual['mean_states'][0], first)
    a = transition_matrix(.05)
    cov = a @ np.eye(4) @ a.T + acceleration_process_covariance(.05, .05)
    a = transition_matrix(.1)
    np.testing.assert_allclose(actual['cov_states'][0], a @ cov @ a.T + acceleration_process_covariance(.1, .05))
    assert actual['cov_states'][0, 0, 2] != 0


def test_alignment_rejects_time_and_parameter_mismatches():
    cfg = load_config(ROOT/'integration_config.yaml')
    for stamp in (9.99, 10.3):
        with pytest.raises(ValueError):
            align_prediction(distribution(), stamp, cfg)
    with pytest.raises(ValueError):
        align_prediction({**distribution(), 'acceleration_std': .2}, 10.05, cfg)
    with pytest.raises(ValueError):
        align_prediction({**distribution(), 'valid': False}, 10.05, cfg)


def test_remaining_plan_checks_partial_segments_and_latest_posterior():
    cfg = load_config(ROOT/'integration_config.yaml')
    sup = Supervisor(plan_steps=3, state_age=.2, expiry_margin=0.)
    sup.observe_clock(10., 20.)
    sup.set_state(State(10., 20., 0., 0., 0., .1))
    old = {**distribution(), 'id': 'a', 'stamp_basis': 'gazebo_world_update',
           'mean': [3., 0., 0., 0.], 'covariance': (np.eye(4)*.0001).tolist()}
    req = sup.request(10., 20., (4., 0.))
    from dataclasses import replace
    req = replace(req, obstacles=(old,), prediction_deadline=10.3)
    plan = Result(req, True, True, 0., 0., .01, controls=((0., 0.), (0., .5), (0., 0.)))
    state = State(10.14, 20.14, .014, 0., 0., .1)
    fresh = {**old, 'stamp': 10.12, 'valid_until': 10.4}
    check = recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), (fresh,), cfg, .25)
    assert check['safe'] and check['plan_id'] == plan.request.plan_id
    assert check['times'] == pytest.approx([10.14, 10.2, 10.3])
    assert check['end'] == pytest.approx(10.3)
    with_static = dict(cfg, static_obstacles=[[.3, 0., .2]])
    assert not recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan),
                                      (fresh,), with_static, .25)['safe']
    # Crossing the robot within the first fraction of a segment is detected,
    # even if the obstacle posterior and plan were once valid.
    near = {**fresh, 'mean': [.54, 0., 0., 0.]}
    assert not recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), (near,), cfg, .25)['safe']
    # This posterior crosses the robot within the 60 ms remainder although
    # both endpoints of that partial segment are outside the clearance.
    crossing = {**fresh, 'mean': [-1.5, 0., 30., 0.]}
    assert not recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), (crossing,), cfg, .25)['safe']
    with pytest.raises(ValueError):
        recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), ({**fresh, 'stamp': 10.15},), cfg, .25)
    with pytest.raises(ValueError):
        recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), ({**fresh, 'valid_until': 10.25},), cfg, .25)
    with pytest.raises(ValueError):
        recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), ({**fresh, 'id': 'b'},), cfg, .25)
    with pytest.raises(ValueError):
        recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), ({**fresh, 'forecast_dt': float('nan')},), cfg, .25)
    with pytest.raises(ValueError):
        recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), ({**fresh, 'valid': 'true'},), cfg, .25)
    invalid_cov = np.eye(4)*.0001
    invalid_cov[0, 0] = -.1
    with pytest.raises(ValueError):
        recheck_remaining_plan(plan, state, 10.15, sup.plan_end(plan), ({**fresh, 'covariance': invalid_cov.tolist()},), cfg, .25)


def test_remaining_plan_supports_less_than_one_tenth_second():
    cfg = load_config(ROOT/'integration_config.yaml')
    from dataclasses import replace
    sup = Supervisor(plan_steps=3, state_age=.2, expiry_margin=0.)
    sup.observe_clock(10., 20.)
    sup.set_state(State(10., 20., 0., 0., 0., .1))
    obs = {**distribution(), 'id': 'a', 'stamp_basis': 'gazebo_world_update',
           'mean': [3., 0., 0., 0.], 'covariance': (np.eye(4)*.0001).tolist(), 'valid_until': 10.4}
    req = replace(sup.request(10., 20., (4., 0.)), obstacles=(obs,), prediction_deadline=10.4)
    plan = Result(req, True, True, 0., 0., .01, controls=((0., 0.),)*3)
    state = State(10.26, 20.26, .026, 0., 0., .1)
    proof = recheck_remaining_plan(plan, state, 10.27, sup.plan_end(plan), (obs,), cfg, .25)
    assert proof['safe'] and proof['times'] == pytest.approx([10.26, 10.3])


def test_integrated_shadow_retains_negative_initial_speed_and_warm_start():
    engine = ShadowEngine(ROOT/'integration_config.yaml')
    data = {'state': [0., 0., 0., -.02], 'goal': [2., 0.], 'previous': [0., 0.],
            'stamp': 10.05, 'seed': 2026, 'speed_limit': .25,
            'obstacles': [{**distribution(), 'covariance': (np.eye(4)*.001).tolist()}]}
    first = engine.solve(data)
    costs = first['costs']
    assert costs['risk'] == pytest.approx(engine.config['risk']['weight'] * first['risk_cost'])
    assert costs['total'] == pytest.approx(sum(costs[key] for key in ('goal', 'control', 'risk', 'slack')))
    assert first['states'][0][3] == -.02
    assert min(row[3] for row in first['states'][1:]) >= -1e-8
    assert max(row[3] for row in first['states'][1:]) <= .25 + 1e-8
    assert first['accepted']
    prediction = [{k: np.asarray(v) for k, v in p.items()} for p in first['predictions']]
    cfg = engine.config
    context = prepare_risk_context(prediction, cfg['model']['sample_count'], np.random.default_rng(data['seed']),
        **{key: cfg['risk'][key] for key in ('theta_min', 'theta_max', 'sigma_ref')})
    states = np.asarray(first['states'])[1:]
    velocities = states[:, 3, None] * np.column_stack((np.cos(states[:, 2]), np.sin(states[:, 2])))
    replay = evaluate_candidate(states[:, :2], velocities, context, cfg['loss'])
    assert replay['total_risk'] == pytest.approx(first['risk_cost'], abs=1e-10)
    np.testing.assert_allclose(context.theta, first['theta'], atol=1e-12)
    second = engine.solve(data)
    assert second['warm_started']
    with pytest.raises(ValueError):
        engine.solve({**data, 'state': [0., 0., 0., -.2]})
    above = engine.solve({**data, 'state': [0., 0., 0., .251]})
    assert above['states'][0][3] == .251
    assert max(row[3] for row in above['states'][1:]) <= .25 + 1e-8
    with pytest.raises(ValueError):
        engine.solve({**data, 'state': [0., 0., 0., .36]})


def test_integrated_shadow_empty_scene_keeps_speed_constraint():
    engine = ShadowEngine(ROOT/'integration_config.yaml')
    data = {'state': [0., 0., 0., 0.], 'goal': [2., 0.], 'previous': [0., 0.],
            'stamp': 10., 'seed': 2026, 'speed_limit': .25,
            'obstacles': [], 'solve_budget': .15}
    result = engine.solve(data)
    assert result['accepted']
    assert result['risk_cost'] == 0.
    assert result['theta'] == result['sigma'] == []
    assert all(-1e-8 <= state[3] <= .25 + 1e-8 for state in result['states'][1:])


def test_lidar_alignment_requires_matching_process_noise():
    cfg=load_config(ROOT/'integration_config.yaml')
    obs={**distribution(),'acceleration_std':.4}
    assert align_prediction(obs,10.05,cfg,.4)['mean_states'].shape == (20,4)
    with pytest.raises(ValueError): align_prediction(obs,10.05,cfg,.05)


def test_lidar_recheck_empty_new_ids_and_per_obstacle_radius():
    from dataclasses import replace
    cfg=load_config(ROOT/'integration_config.yaml')
    sup=Supervisor(plan_steps=3,state_age=.2,expiry_margin=0.)
    sup.observe_clock(10.,20.);sup.set_state(State(10.,20.,0.,0.,0.,.1))
    item={**distribution(),'id':'a','stamp_basis':'lidar_scan','acceleration_std':.4,
          'mean':[1.,0.,0.,0.],'covariance':(np.eye(4)*.0001).tolist(),'radius':.2}
    req=replace(sup.request(10.,20.,(4.,0.)),obstacles=(item,),prediction_deadline=10.3,
                static_obstacles=(),stamp_basis='lidar_scan',expected_acceleration_std=.4)
    plan=Result(req,True,True,0.,0.,.01,controls=((0.,0.),)*3)
    state=State(10.14,20.14,.014,0.,0.,.1)
    opts=dict(allowed_stamp_basis='lidar_scan',expected_acceleration_std=.4,static_obstacles=())
    assert recheck_remaining_plan(plan,state,10.15,sup.plan_end(plan),(),cfg,.25,**opts)['safe']
    assert recheck_remaining_plan(plan,state,10.15,sup.plan_end(plan),(item,),cfg,.25,**opts)['safe']
    assert not recheck_remaining_plan(plan,state,10.15,sup.plan_end(plan),({**item,'radius':.8},),cfg,.25,**opts)['safe']
    with pytest.raises(ValueError): recheck_remaining_plan(plan,state,10.15,sup.plan_end(plan),({**item,'id':'new'},),cfg,.25,**opts)
    with pytest.raises(ValueError): recheck_remaining_plan(plan,state,10.15,sup.plan_end(plan),(item,),cfg,.25,**{**opts,'expected_acceleration_std':.05})
    assert recheck_remaining_plan(plan,state,10.15,sup.plan_end(plan),(item,),cfg,.25,**{**opts,'static_obstacles':((1.,1.,.2),)})['safe']
    assert not recheck_remaining_plan(plan,state,10.15,sup.plan_end(plan),(item,),cfg,.25,**{**opts,'static_obstacles':((.3,0.,.2),)})['safe']


def test_static_checks_accept_jitter_and_reject_new_blocker():
    from dataclasses import replace
    from sa_srm_mpc_ros.srm_shadow import static_remaining_plan_safe, static_new_plan_safe
    cfg=load_config(ROOT/'integration_config.yaml')
    sup=Supervisor(plan_steps=3,state_age=.2,expiry_margin=0.)
    sup.observe_clock(10.,20.); sup.set_state(State(10.,20.,0.,0.,0.,.1))
    req=replace(sup.request(10.,20.,(4.,0.)),static_obstacles=((1.,1.,.2),))
    predicted=tuple((i*.01,0.,0.,.1) for i in range(21))
    plan=Result(req,True,True,0.,0.,.01,controls=((0.,0.),)*3,predicted=predicted)
    state=State(10.14,20.14,.014,0.,0.,.1)
    for x in (.998, 1.002):
        assert static_remaining_plan_safe(plan,state,10.15,sup.plan_end(plan),((x,1.,.2),),cfg)
        assert static_new_plan_safe(plan,state,10.15,sup.plan_end(plan),((x,1.,.2),),cfg)
    blocker=((.3,0.,.2),)
    assert not static_remaining_plan_safe(plan,state,10.15,sup.plan_end(plan),blocker,cfg)
    assert not static_new_plan_safe(plan,state,10.15,sup.plan_end(plan),blocker,cfg)
    with pytest.raises(ValueError):
        static_remaining_plan_safe(plan,state,10.15,sup.plan_end(plan),((float('nan'),0.,.2),),cfg)


def test_lidar_speed_change_preserves_and_projects_warm_seed():
    cfg = load_config(ROOT/'integration_config.yaml')
    engine = ShadowEngine(ROOT/'integration_config.yaml')
    n = cfg['base'].model['horizon']
    engine.solver.seed_solver._last_controls = np.tile([.5, 0.], (n, 1))
    engine.solver.last_slack = np.empty((0,n))
    engine.last_speed_limit = .4
    request = {'state':[0.,0.,0.,.3], 'stamp':10., 'goal':(2.,0.), 'previous':(0.,0.), 'speed_limit':.25, 'obstacles':(), 'static_obstacles':(), 'stamp_basis':'lidar_scan', 'seed':1}
    result=engine.solve(request)
    assert result['warm_started']
    assert result['states'][1][3] <= .25+1e-8
