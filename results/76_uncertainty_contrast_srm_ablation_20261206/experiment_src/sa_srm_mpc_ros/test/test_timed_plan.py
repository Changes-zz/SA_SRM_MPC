from dataclasses import replace

import pytest

from sa_srm_mpc_ros.core import Result, State, Supervisor
from sa_srm_mpc_ros.lease_protocol import ShadowLeaseEncoder


def setup_plan():
    sup = Supervisor(plan_steps=3, state_age=.3, command_step=.05, expiry_margin=0.)
    sup.observe_clock(1., 10.)
    sup.set_state(State(1., 10., 0., 0., 0., .4))
    req = sup.request(1., 10., (1., 0.))
    result = Result(req, True, True, .2, .1, .01,
                    controls=((.2, .1), (-.4, .3), (.6, -.2)))
    assert sup.accept(result, 1., 10.01)
    return sup, result


def test_controls_follow_original_time_and_split_at_boundary():
    sup, result = setup_plan()
    assert sup.control_at(result, 1.099)[1] == .1
    assert sup.control_at(result, 1.1)[1] == .3
    assert sup.control_at(result, 1.2)[1] == -.2
    assert sup.tick(1.08, 10.08) == pytest.approx((.4 + .2*.02 - .4*.03, .1))
    assert sup.tick(1.1, 10.1)[1] == .3
    with pytest.raises(ValueError):
        sup.control_at(result, 1.3)
    assert sup.tick(1.3, 10.15) == (0., 0.)


def test_reject_invalid_or_incomplete_future_controls():
    for controls in (((.2, .1),), ((.2, .1), (float('nan'), 0), (.1, 0)),
                     ((.2, .1), (.1, 1.6), (.1, 0))):
        sup, result = setup_plan()
        request = sup.request(1., 10.02, (1., 0.))
        assert not sup.accept(replace(result, request=request, controls=controls), 1.01, 10.03)


def test_issue_time_lease_cannot_outlive_original_plan():
    sup, result = setup_plan()
    encoder = ShadowLeaseEncoder(123)
    cmd = encoder.command(0, 1.19, result.request, .2, .1, sup.plan_end(result))
    assert cmd[5:7] == pytest.approx([1.19, 1.29])
    with pytest.raises(ValueError):
        encoder.command(0, 1.201, result.request, .2, .1, sup.plan_end(result))
