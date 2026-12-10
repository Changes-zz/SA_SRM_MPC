"""HUD telemetry must preserve weighted terms and reject misleading data."""
import json
from types import SimpleNamespace as N
from unittest.mock import Mock

import pytest
from sa_srm_mpc_ros.cost_hud import cost_hud_json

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


@pytest.mark.parametrize('overrides', [
    {'costs': {}}, {'costs': {**COSTS, 'total': 999.}},
    {'costs': {**COSTS, 'risk': float('nan')}}, {'costs': {**COSTS, 'slack': -1.}},
    {'stamp': float('nan')}, {'speed': float('inf')}, {'elapsed': -.01},
    {'horizon': 0}, {'horizon': True}, {'horizon': 20.5}, {'dt': 0.}, {'accepted': 'yes'},
    {'elapsed': 1e308}, {'dt': 1e308},
])
def test_invalid_payload_clears_costs_instead_of_reusing_old_data(overrides):
    assert payload(**overrides) == {'schema': 1, 'valid': False}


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
