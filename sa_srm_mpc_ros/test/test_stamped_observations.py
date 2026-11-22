import json
from types import SimpleNamespace

import pytest
pytest.importorskip('rclpy')
from rclpy.clock import ClockType
from rclpy.time import Time
from sa_srm_mpc_ros.obstacle_prediction_node import PredictionNode
from sa_srm_mpc_ros.srm_shadow_node import result_usable
from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking, prediction_validity
import numpy as np


class Publisher:
    def __init__(self): self.messages = []
    def publish(self, msg): self.messages.append(msg)


def time_at(t):
    return Time(nanoseconds=round(t * 1e9), clock_type=ClockType.ROS_TIME)


def harness():
    h = SimpleNamespace(tracker=ObstacleTracking(), max_observation_age=.3, output_lifetime=.2,
        last_sample=None, last_receipt_clock=None, epoch=0, name='obstacle', std=.15,
        period=.1, loss_start=-1., loss_end=-1., rng=np.random.default_rng(4), trace=None,
        prediction_validity=prediction_validity, receipt=1.03)
    h.get_clock = lambda: SimpleNamespace(now=lambda: time_at(h.receipt))
    for name in ('status', 'distribution', 'estimate', 'path', 'ellipses'):
        setattr(h, name, Publisher())
    return h


def test_source_time_survives_transport_and_expired_and_reordered_observations_are_rejected():
    h = harness()
    p = SimpleNamespace(x=1., y=2.)
    PredictionNode.process_position(h, p, time_at(1.), True)
    data = json.loads(h.distribution.messages[-1].data)
    assert data['stamp'] == data['source_stamp'] == 1.
    assert data['receipt_stamp'] == pytest.approx(1.03)
    assert data['source_to_receipt_sim'] == pytest.approx(.03)
    assert data['valid_until'] == pytest.approx(1.2)
    assert h.estimate.messages[-1].header.stamp.sec == 1
    h.receipt = 1.35
    PredictionNode.process_position(h, p, time_at(.99), True)
    PredictionNode.process_position(h, p, time_at(1.02), True)
    PredictionNode.process_position(h, p, time_at(3.), True)
    assert h.last_sample == 1. and len(h.status.messages) == 1
    assert h.epoch == 0


def test_clock_reset_reinitializes_without_retiming_the_source():
    h = harness()
    p = SimpleNamespace(x=1., y=2.)
    PredictionNode.process_position(h, p, time_at(1.), True)
    h.receipt = .53
    PredictionNode.process_position(h, p, time_at(.5), True)
    assert h.epoch == 1 and h.last_sample == .5
    assert json.loads(h.status.messages[-1].data)['source_stamp'] == .5


@pytest.mark.parametrize('accepted,fresh,valid,expected', [
    (True, True, True, True), (False, True, True, False),
    (True, False, True, False), (True, True, False, False)])
def test_shadow_result_usable_only_with_all_guards(accepted, fresh, valid, expected):
    assert result_usable(accepted, fresh, valid) is expected


def test_staggered_stamped_predictors_align_to_shared_period_grid():
    a = harness()
    b = harness()
    p = SimpleNamespace(x=1., y=2.)
    a.receipt = 1.01
    PredictionNode.process_position(a, p, time_at(1.001), True)
    b.receipt = 1.03
    PredictionNode.process_position(b, p, time_at(1.021), True)
    assert a.last_sample == pytest.approx(1.001) and b.last_sample == pytest.approx(1.021)
    for t in (1.041, 1.061, 1.081, 1.101):
        a.receipt = b.receipt = t + 0.01
        PredictionNode.process_position(a, p, time_at(t), True)
        PredictionNode.process_position(b, p, time_at(t), True)
    assert a.last_sample == pytest.approx(1.101) and b.last_sample == pytest.approx(1.101)
