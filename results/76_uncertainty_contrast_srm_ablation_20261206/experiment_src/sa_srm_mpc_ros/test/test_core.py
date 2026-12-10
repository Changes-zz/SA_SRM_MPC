import math
from dataclasses import replace

import pytest

from sa_srm_mpc_ros.core import Request, Result, State, StateAdapter, Supervisor


def make_state(t=1., received=10., v=0.4, x=0., yaw=0.):
    return State(t, received, x, 0., yaw, v)


def setup_plan(a=0.6, omega=0.2, received_ros=1.0):
    sup = Supervisor(state_age=0.2)
    sup.observe_clock(1., 10.)
    sup.set_state(make_state())
    req = sup.request(1., 10., (5., 3.))
    result = Result(req, True, True, a, omega, .01)
    assert sup.accept(result, received_ros, 10.01)
    return sup, req, result


def test_integrate_twenty_hz_and_expire_at_original_stamp():
    sup, _, _ = setup_plan()
    assert sup.tick(1.05, 10.05)[0] == pytest.approx(.43)
    # The first segment ends at t=1.1; cannot execute its endpoint.
    assert sup.tick(1.1, 10.1) == (0., 0.)
    # Equivalent two full valid intervals for the mathematical integration law,
    # with a longer explicitly configured segment.
    sup, _, _ = setup_plan()
    sup.dt = .2
    assert sup.tick(1.05, 10.05)[0] == pytest.approx(.43)
    assert sup.tick(1.1, 10.1)[0] == pytest.approx(.46)


def test_late_plan_only_integrates_after_arrival_and_no_extension():
    sup, req, result = setup_plan(received_ros=1.04)
    assert sup.tick(1.05, 10.05)[0] == pytest.approx(.406)
    assert sup.tick(1.1, 10.1) == (0., 0.)
    assert not sup.accept(result, 1.1, 10.1)
    assert req.state.stamp == 1.


def test_speed_clamp_and_feedback_reset():
    sup, _, _ = setup_plan(a=1.)
    sup.set_state(make_state(v=.99))
    request = sup.request(1., 10.01, (5., 3.))
    assert sup.accept(Result(request, True, True, 1., 1.5, .01), 1., 10.02)
    assert sup.tick(1.05, 10.05) == pytest.approx((1., 1.5))
    assert sup.previous[1] == 1.5
    assert sup.tick(1.1, 10.1) == (0., 0.)
    assert sup.previous[0] == pytest.approx(-20.)


@pytest.mark.parametrize('kwargs', [dict(accepted=False), dict(success=False), dict(a=float('nan')),
                                    dict(omega=float('inf')), dict(a=1.1), dict(elapsed=.101)])
def test_bad_solver_result_stops(kwargs):
    sup, _, result = setup_plan()
    assert not sup.accept(replace(result, **kwargs), 1.01, 10.02)
    assert sup.tick(1.02, 10.03) == (0., 0.)


def test_reject_old_id_epoch_goal_and_late_result():
    sup, req, result = setup_plan()
    sup.request(1., 10.01, (5., 3.))
    assert not sup.accept(result, 1.01, 10.02)
    newest = sup.request(1., 10.02, (5., 3.))
    r = replace(result, request=newest)
    sup.goal_revision += 1
    assert not sup.accept(r, 1.01, 10.03)
    sup.goal_revision -= 1
    assert not sup.accept(r, 1.01, 10.2)
    sup.epoch += 1
    assert not sup.accept(r, 1.01, 10.03)


def test_stale_state_clock_reset_pause_and_competing_writer():
    sup, _, result = setup_plan()
    assert sup.tick(1.05, 10.05, exclusive=False) == (0., 0.)
    sup, _, result = setup_plan()
    assert sup.tick(1.05, 10.31) == (0., 0.)
    assert sup.tick(.5, 10.32) == (0., 0.)
    assert sup.epoch >= 1 and sup.state is None
    assert not sup.accept(result, .51, 10.33)
    sup, _, _ = setup_plan()
    assert sup.tick(1., 10.25) == (0., 0.)
    assert sup.tick(1.01, 10.26) == (0., 0.)
    assert sup.epoch >= 1 and sup.state is None


def test_projection_yaw_unwrap_invalid_input():
    a = StateAdapter()
    def odom(t, x, y, yaw, frame='world'):
        return a.update(t, t, frame, 'base_link', x, y, 0., 0., math.sin(yaw/2), math.cos(yaw/2))
    assert odom(1., 0., 0., math.pi/2) is None
    assert odom(1.1, 0., .05, math.pi/2).v == pytest.approx(.5)
    a.reset()
    assert odom(2., 0., 0., math.pi-.01) is None
    assert odom(2.1, -.01, 0., -math.pi+.01).yaw > math.pi
    with pytest.raises(ValueError):
        odom(2.2, -.02, 0., math.pi, frame='odom')
    with pytest.raises(ValueError):
        a.update(3., 3., 'world', 'base_link', 0., 0., 0., 0., 0., 0.)
    assert odom(4., 0., 0., 0.) is None
    assert odom(4.1, -.01, 0., 0.).v == pytest.approx(-.1)
    assert odom(4.2, -.21, 0., 0.).v == pytest.approx(-2.)


def test_invalid_state_revokes_inflight_result_even_if_state_recovers():
    sup, req, result = setup_plan()
    sup.invalidate('odometry invalid', True)
    sup.set_state(make_state())
    assert not sup.accept(result, 1.01, 10.02)
    newer = sup.request(1.01, 10.03, (5., 3.))
    assert sup.accept(replace(result, request=newer), 1.01, 10.04)


def test_nonfinite_prediction_is_rejected():
    sup, _, result = setup_plan()
    assert not sup.accept(replace(result, predicted=((0., float('nan')),)), 1.01, 10.02)


def test_future_odometry_is_buffered_without_changing_stamp_and_ordered():
    from sa_srm_mpc_ros.core import OdomBuffer
    b = OdomBuffer(capacity=2)
    b.put(1.01, 'first')
    b.put(1.02, 'second')
    assert list(b.ready(1.0)) == []
    assert list(b.ready(1.015)) == ['first']
    assert list(b.ready(1.02)) == ['second']
    with pytest.raises(ValueError):
        b.put(1.02, 'duplicate')
    b.put(0.5, 'after reset')
    assert list(b.ready(0.5)) == ['after reset']


def test_failure_and_stale_odom_stop_after_active_command():
    sup, _, result = setup_plan()
    assert sup.tick(1.05, 10.05)[0] > 0
    assert not sup.accept(replace(result, accepted=False), 1.06, 10.06)
    assert sup.tick(1.07, 10.07) == (0., 0.)
    sup, _, _ = setup_plan()
    assert sup.tick(1.05, 10.05)[0] > 0
    # Keep /clock progressing in steady time; odometry is stale by ROS time.
    assert sup.tick(1.25, 10.2) == (0., 0.)


def test_result_received_between_publish_ticks_integrates_only_remaining_interval():
    sup, _, _ = setup_plan(received_ros=1.03)
    # Result arrived at 1.03; the next 20 Hz publication is 1.05.
    assert sup.tick(1.05, 10.05)[0] == pytest.approx(.4 + .6*.02)
    assert sup.tick(1.1, 10.1) == (0., 0.)


def test_forward_velocity_target_uses_future_control_interval_without_extending_lease():
    sup, _, _ = setup_plan(received_ros=1.03)
    sup.command_step = .05
    assert sup.tick(1.05, 10.05)[0] == pytest.approx(.4 + .6*.05)
    assert sup.tick(1.1, 10.1) == (0., 0.)


def test_expiry_watchdog_requests_stop_before_original_deadline():
    sup, _, _ = setup_plan()
    assert sup.tick(1.05, 10.05)[0] > 0.
    assert not sup.watchdog(1.08, 10.08)
    assert sup.watchdog(1.09, 10.09)
    assert sup.plan is None
    assert sup.stop_command(1.09) == (0., 0.)
    assert sup.previous[0] < 0.
    assert sup.tick(1.1, 10.1) == (0., 0.)


def test_driver_guarded_mode_still_stops_at_the_original_deadline():
    sup, _, _ = setup_plan()
    sup.expiry_margin = 0.
    assert not sup.watchdog(1.099, 10.08)
    assert sup.watchdog(1.1, 10.1)
    assert sup.plan is None


def test_goal_stop_condition_matches_original_stage1_boundaries():
    from sa_srm_mpc_ros.core import goal_reached
    state = make_state(x=.1, v=.05)
    assert goal_reached(state, (0., 0.), .1, .05)
    assert not goal_reached(replace(state, x=.1001), (0., 0.), .1, .05)
    assert not goal_reached(replace(state, v=.0501), (0., 0.), .1, .05)
    assert not goal_reached(replace(state, x=float('nan')), (0., 0.), .1, .05)


def test_motion_is_locked_after_lease_alarm():
    from sa_srm_mpc_ros.core import require_shadow_mode
    require_shadow_mode(True)
    for value in (False, None, 'false', 0):
        with pytest.raises(RuntimeError, match='locked'):
            require_shadow_mode(value)
