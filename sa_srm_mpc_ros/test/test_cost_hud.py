"""HUD telemetry must preserve weighted terms and reject misleading data."""
import json
from types import SimpleNamespace as N
from unittest.mock import Mock

import pytest
from sa_srm_mpc_ros.cost_hud import cost_hud_json, scene_status, terminal_telemetry

COSTS = dict(goal=20., control=2., risk=6., slack=4., total=32.)


def payload(**overrides):
    params = dict(costs=COSTS, stamp=2., speed=.28, elapsed=.105, accepted=False,
                  horizon=20, dt=.1, plan_id=7)
    params.update(overrides)
    return json.loads(cost_hud_json(**params))


def test_weighted_terms_horizon_and_rejection_are_preserved():
    p = payload()
    assert p['valid'] and p['schema'] == 1
    assert p['raw'] == COSTS and p['N'] == 20 and p['T'] == 2.
    assert p['solve_ms'] == 105. and not p['accepted']
    assert p['raw']['risk']/p['N'] == .3
    assert p['horizon_label'] == '20×0.1'


@pytest.mark.parametrize('overrides', [
    {'costs': {}}, {'costs': {**COSTS, 'total': 999.}},
    {'costs': {**COSTS, 'risk': float('nan')}}, {'costs': {**COSTS, 'slack': -1.}},
    {'stamp': float('nan')}, {'speed': float('inf')}, {'elapsed': -.01},
    {'horizon': 0}, {'horizon': True}, {'horizon': 20.5}, {'dt': 0.}, {'accepted': 'yes'},
    {'elapsed': 1e308}, {'dt': 1e308},
])
def test_invalid_payload_clears_costs_instead_of_reusing_old_data(overrides):
    assert payload(**overrides) == {'schema': 1, 'valid': False}


@pytest.mark.parametrize('steps,total,label', [
    ([.1]*10+[.2]*10, 3., '10×0.1+10×0.2'),
    ([.1]*8+[.2]*12, 3.2, '8×0.1+12×0.2'),
    ([.1]*3+[.2]*14+[.3]*3, 4., '3×0.1+14×0.2+3×0.3'),
])
def test_nonuniform_horizon_describes_the_actual_grid_without_changing_costs(steps, total, label):
    before = list(steps)
    p = payload(dt_schedule=steps)
    assert p['valid'] and p['T'] == total and p['N'] == 20 and p['dt'] == .1
    assert p['horizon_label'] == label and p['raw'] == COSTS and steps == before


@pytest.mark.parametrize('steps', [[], [.1]*19, [.1]*21, [float('nan')]*20,
                                   [.1]*19+[0.], [.1]*19+[-.1], [True]*20])
def test_invalid_prediction_grid_cannot_show_a_misleading_horizon(steps):
    assert payload(dt_schedule=steps) == {'schema': 1, 'valid': False}


def test_optional_endpoints_are_backwards_compatible_and_saturation_is_explicit():
    legacy = payload()
    assert legacy['schema'] == 1 and legacy['valid']
    assert all(k not in legacy for k in ('sigma_end', 'theta_end', 'status_label'))
    p = payload(sigma_end=.7, theta_end=5., status_label='BLACKOUT / COASTING')
    assert p['sigma_end'] == .7 and p['theta_end'] == 5. and p['theta_saturated']
    assert p['status_label'] == 'BLACKOUT / COASTING'
    assert payload(theta_end=0.)['theta_saturated'] is False


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -.1, True, 'invalid'])
def test_bad_optional_endpoints_are_hidden_without_losing_valid_costs(value):
    p = payload(sigma_end=value, theta_end=value, status_label='\n')
    assert p['valid'] and p['raw'] == COSTS
    assert all(k not in p for k in ('sigma_end', 'theta_end', 'theta_saturated', 'status_label'))


def test_scene_banner_uses_observed_state_without_inventing_blackout_cause():
    scene = dict(valid=True, obstacles=[dict(status='active')])
    assert scene_status(scene) is None
    scene['obstacles'][0]['status'] = 'coasting'
    assert scene_status(scene) == 'COASTING'
    scene['blackout_active'] = True
    assert scene_status(scene) == 'BLACKOUT / COASTING'
    scene['obstacles'] = []
    assert scene_status(scene) == 'BLACKOUT'
    scene['valid'] = False
    assert scene_status(scene) is None


def test_terminal_maxima_use_the_last_prediction_step_and_keep_saturation_sigma():
    r = N(sigma_end=(), theta_end=(), sigma=((.8, .3), (.2, .7)), theta=((5., 3.), (2., 5.)))
    assert terminal_telemetry(r) == (.7, 5.)
    r.sigma_end = (.9, .6)
    r.theta_end = (4., 4.5)
    assert terminal_telemetry(r) == (.9, 4.5)


def test_legacy_result_sigma_observation_uses_original_cv_and_does_not_mutate_request():
    from pathlib import Path
    from copy import deepcopy
    from integration.settings import load_config
    from sa_srm_mpc_ros.core import Request, Result, State
    config = load_config(Path(__file__).resolve().parents[2]/'integration_config.yaml')
    obstacle = dict(stamp=1., valid_until=2., acceleration_std=.4, forecast_dt=.1,
                    valid=True, frame='world', mean=[0., 0., 0., 0.],
                    covariance=[[.01 if i == j else 0. for j in range(4)] for i in range(4)])
    request = Request(1, 0, 0, State(1., 10., 0., 0., 0., .1), (2., 0.), (0., 0.), 10.,
                      obstacles=(obstacle,), expected_acceleration_std=.4)
    result = Result(request, True, True, 0., 0., .05, theta=((3., 5.),))
    before = deepcopy(obstacle)
    sigma, theta = terminal_telemetry(result, config)
    assert sigma == pytest.approx(.3043681981) and theta == 5.
    assert obstacle == before and result.request is request and result.theta == ((3., 5.),)
    obstacle['stamp'] = 1.1  # Future posterior: clear optional sigma, retain real theta.
    assert terminal_telemetry(result, config) == (None, 5.)


def test_result_callback_publishes_live_supervisor_speed_and_keeps_trace():
    pytest.importorskip('rclpy')
    from sa_srm_mpc_ros.core import Request, Result, State
    from sa_srm_mpc_ros.node import SafeMPC
    state = State(1., 10., .2, .3, 0., .1)
    request = Request(1, 0, 0, state, (2., 0.), (0., 0.), 10.)
    result = Result(request, True, True, 0., 0., .105, costs=tuple(COSTS.items()))
    fake = N(hud_publisher=Mock(), hud_horizon=20, hud_dt=.1,
             supervisor=N(state=N(v=.25), reason='test', plan_end=lambda _: 2.), trace=Mock())
    SafeMPC._emit_result_trace(fake, result, 1.2, 10.2, False)
    p = json.loads(fake.hud_publisher.publish.call_args.args[0].data)
    assert p['valid'] and p['speed'] == .25 and p['raw'] == COSTS
    assert p['N'] == 20 and p['N'] != len(result.controls) and not p['accepted']
    assert fake.trace.emit.call_args.kwargs['costs'] == COSTS


@pytest.mark.parametrize('age,label', [(.05, 'COASTING'), (.4, None)])
def test_result_callback_observes_endpoints_and_only_fresh_scene_without_changing_result(age, label):
    pytest.importorskip('rclpy')
    from sa_srm_mpc_ros.core import Request, Result, State
    from sa_srm_mpc_ros.node import SafeMPC
    request = Request(1, 0, 0, State(1., 10., .2, .3, 0., .1), (2., 0.), (0., 0.), 10.)
    result = Result(request, True, True, 0., 0., .09, sigma_end=(.4, .6),
                    theta=((3., 5.),), costs=tuple(COSTS.items()))
    scene = dict(valid=True, stamp=1., valid_until=1.5, obstacles=[dict(status='coasting')])
    fake = N(hud_publisher=Mock(), hud_horizon=20, hud_dt=.1, hud_dt_schedule=[.1]*8+[.2]*12,
             lidar_scene=(scene, 10.2-age), r3_config=None,
             supervisor=N(state=N(v=.25), reason='test', plan_end=lambda _: 2.), trace=Mock())
    SafeMPC._emit_result_trace(fake, result, 1.2, 10.2, False)
    p = json.loads(fake.hud_publisher.publish.call_args.args[0].data)
    assert p['T'] == 3.2 and p['sigma_end'] == .6 and p['theta_end'] == 5.
    assert p.get('status_label') == label and p['theta_saturated']
    assert result.accepted and fake.trace.emit.call_args.kwargs['accepted'] is False
    assert fake.trace.emit.call_args.kwargs['theta'] == result.theta
