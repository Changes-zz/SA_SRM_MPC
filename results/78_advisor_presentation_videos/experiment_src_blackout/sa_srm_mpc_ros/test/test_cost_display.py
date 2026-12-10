"""Display the accepted plan's weighted objective, without obsolete SRM text."""
from types import SimpleNamespace as N
from unittest.mock import Mock, patch

import pytest
pytest.importorskip('rclpy')
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from visualization_msgs.msg import Marker
from sa_srm_mpc_ros.core import Request, State
from sa_srm_mpc_ros.cost_markers import cost_marker
from sa_srm_mpc_ros.node import SafeMPC
from sa_srm_mpc_ros.worker import stage4_solve


COSTS = dict(goal=20., control=2., risk=6., slack=4., total=32.)


def test_costs_survive_worker_handoff_and_replace_old_marker():
    state = State(1., 10., .2, .3, 0., .1)
    request = Request(1, 0, 0, state, (2., 0.), (0., 0.), 10., speed_limit=.28)
    output = dict(accepted=True, solver_success=True, fallback_reason='',
        controls=[[0., 0.]]*3, states=[[.2, .3, 0., .1]]*4, status=0, message='',
        risk_cost=3., costs=COSTS, theta=[], raw_violation=0., first_step_slack=0.,
        iterations=1, warm_started=False)
    engine = N(config={'simulation': {'sampling_seed': 1}}, solve=lambda _: output)
    with patch('sa_srm_mpc_ros.worker._preload_stage4', return_value=engine):
        result = stage4_solve(request, '/tmp')
    fake = N(adapter=N(frame='world'), plan_publisher=Mock(), risk_publisher=Mock(),
        get_clock=lambda: N(now=lambda: N(to_msg=lambda: Time(sec=1))))
    SafeMPC._publish_predicted_path(fake, result)
    marker = fake.risk_publisher.publish.call_args.args[0]
    assert dict(result.costs) == COSTS
    assert marker.ns == 'mpc_risk' and marker.id == 0 and marker.action == Marker.ADD
    assert 'Risk (weighted): 6' in marker.text and 'TOTAL: 32' in marker.text
    assert 'Goal: 20' in marker.text and 'Control: 2' in marker.text and 'Slack: 4' in marker.text
    assert 'SRM sum' not in marker.text
    assert marker.header.frame_id == 'world'
    assert marker.lifetime.sec == 0 and marker.lifetime.nanosec == 400_000_000
    assert len(fake.plan_publisher.publish.call_args.args[0].poses) == 4


@pytest.mark.parametrize('values', [(), {'risk': 3.}, {**COSTS, 'total': 999.},
    {**COSTS, 'risk': float('nan')}, {**COSTS, 'slack': -1.}])
def test_missing_nonfinite_or_inconsistent_costs_clear_old_display(values):
    marker = cost_marker(Header(frame_id='world'), (0., 0.), values)
    assert marker.action == Marker.DELETE
    assert marker.ns == 'mpc_risk' and marker.id == 0
