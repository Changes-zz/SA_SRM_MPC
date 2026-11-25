import numpy as np
import pytest
from sa_srm_mpc_ros.lidar_scene_policy import StaticClassifier


def track(stamp, speed=0., x=0., y=0., status='active', sigma=.0965):
    return {'id': 'obstacle', 'stamp': stamp, 'status': status, 'radius': .2,
            'mean': [x, y, speed, 0.],
            'covariance': np.diag([.01, .01, sigma**2, sigma**2]).tolist()}


def enter_static(c):
    for i in range(10):
        dynamic, static = c.update([track(1+i*.1, speed=.019)])
        assert dynamic and not static
    return c.update([track(2., speed=.019)])


def test_entry_uses_velocity_mean_and_one_second_active():
    c = StaticClassifier()
    dynamic, static = enter_static(c)
    assert not dynamic and len(static)==1
    assert static[0][2] == pytest.approx(.412)  # covariance radius plus conservative deadband


def test_hysteresis_and_immediate_speed_or_coasting_exit():
    c = StaticClassifier()
    enter_static(c)
    assert c.update([track(2.1, speed=.10)])[1]
    assert c.update([track(2.2, speed=.121)])[0]
    c = StaticClassifier(); enter_static(c)
    assert c.update([track(2.1, status='coasting')])[0]
    for i in range(1, 10):
        assert c.update([track(2.1+i*.1)])[0]


def test_full_window_span_and_exit():
    c = StaticClassifier(); enter_static(c)
    assert c.update([track(2.1, x=.121)])[0]
    c = StaticClassifier()
    for i in range(15):
        dynamic, static = c.update([track(1+i*.1, x=.06 if i%2 else -.06)])
        assert dynamic and not static  # pairwise span .12, even when first-to-last is small


def test_timestamp_gap_and_backwards_reset_entry():
    c = StaticClassifier(); enter_static(c)
    assert c.update([track(2.3)])[0]
    for i in range(5): c.update([track(2.4+i*.1)])
    assert c.update([track(1.)])[0]


def test_invalid_covariance_fails_to_dynamic_and_radius_configurable():
    c = StaticClassifier(radius_sigma=1.5)
    _, static = enter_static(c)
    assert static[0][2] == pytest.approx(.362)
    bad = track(2.1); bad['covariance'][0][0] = float('nan')
    assert c.update([bad])[0]
    with pytest.raises(ValueError): StaticClassifier(radius_sigma=-1.)


def test_optional_zero_speed_test_handles_unusable_covariance():
    c = StaticClassifier(zero_speed_test=True)
    for i in range(11):
        dynamic, static = c.update([track(1+i*.1, sigma=0.)])
        assert dynamic and not static


def test_fast_sensor_requires_window_to_cover_full_enter_duration():
    c = StaticClassifier(window=12)
    for i in range(30):
        dynamic, static = c.update([track(1+i*.05)])
        assert dynamic and not static


def test_static_deadband_covers_jitter_and_resets_on_motion():
    c=StaticClassifier(radius_sigma=1.5)
    _, static=enter_static(c)
    locked=static[0]
    _, jittered=c.update([track(2.1, x=.007)])
    assert jittered[0] == locked
    assert np.linalg.norm(np.array(jittered[0][:2])-[.007,0.])+.35 <= jittered[0][2]
    _, moved=c.update([track(2.2,x=.009)])
    assert moved[0][0] == pytest.approx(.009)
    assert c.update([track(2.3,status='coasting')])[0]
    assert 'static_circle' not in c.history['obstacle']
