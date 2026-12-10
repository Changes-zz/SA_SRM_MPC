import math
import pytest

from sa_srm_mpc_ros.core import StateAdapter, Supervisor


def odom(adapter, t, x):
    return adapter.update(t, 10. + t, 'world', 'base_link', x, 0., 0., 0., 0., 1.)


def test_small_negative_measurement_keeps_sign_timestamp_and_position():
    adapter = StateAdapter()
    assert odom(adapter, 1., 0.) is None
    state = odom(adapter, 1.1, -.000049)
    assert state.v == pytest.approx(-.00049) and state.stamp == 1.1 and state.x == -.000049
    state = odom(adapter, 1.2, .000051)
    assert state.v == pytest.approx(.001)


@pytest.mark.parametrize('speed', [-.00051, -.01, -.3])
def test_signed_reverse_measurements_are_preserved(speed):
    adapter = StateAdapter()
    odom(adapter, 1., 0.)
    assert odom(adapter, 1.1, speed * .1).v == pytest.approx(speed)


def test_large_reverse_is_preserved_for_supervised_stop():
    adapter = StateAdapter()
    odom(adapter, 1., 0.)
    assert odom(adapter, 1.1, -.2).v == pytest.approx(-2.)


def test_tolerance_does_not_accept_stale_state_or_extend_plan():
    adapter = StateAdapter()
    odom(adapter, 1., 0.)
    state = odom(adapter, 1.1, -.00004)
    sup = Supervisor()
    sup.set_state(state)
    assert sup.fresh(1.19, 11.19)
    assert not sup.fresh(1.201, 11.201)
    assert not sup.fresh(1.19, 11.5)


def test_nonfinite_odom_and_invalid_timestamps_still_fail():
    adapter = StateAdapter()
    with pytest.raises(ValueError):
        odom(adapter, 1., math.nan)
    odom(adapter, 1., 0.)
    with pytest.raises(ValueError):
        odom(adapter, 1., 0.)
