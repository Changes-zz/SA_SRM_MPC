from types import SimpleNamespace as N
from unittest.mock import Mock, patch
import json
import numpy as np
import pytest
pytest.importorskip('rclpy')
from sa_srm_mpc_ros.node import SafeMPC
from sa_srm_mpc_ros.lidar_scene import OcclusionSpeedPolicy


def message(visible=True):
    return N(data=json.dumps({'frame':'world','stamp_basis':'lidar_scan','stamp':10.,'valid_until':10.3,
                              'valid':True,'visibility_complete':visible,'obstacles':[],'static_obstacles':[]}))


def test_invalid_scene_causes_fail_closed():
    fake=N(lidar_acceleration_std=.4, lidar_scene=None, get_clock=lambda:N(now=lambda:N(nanoseconds=int(10.1e9))))
    bad=message(); bad.data=bad.data.replace('"valid": true','"valid": false')
    with patch.object(SafeMPC,'_stop_for_prediction_fault') as stop:
        SafeMPC.on_scene.__wrapped__(fake,bad)
    stop.assert_called_once()
    assert fake.lidar_scene is None


def test_occlusion_limits_active_plan_and_clears_it():
    plan=N(request=N(obstacles=(),static_obstacles=()))
    sup=N(speed=(0.,.4),plan=plan,invalidate=Mock(),stop_command=Mock())
    fake=N(lidar_acceleration_std=.4,lidar_scene=None,get_clock=lambda:N(now=lambda:N(nanoseconds=int(10.1e9))),
           supervisor=sup,occlusion_policy=OcclusionSpeedPolicy(.4,.25,.5),_publish_command=Mock(),trace=N(emit=Mock()))
    SafeMPC.on_scene.__wrapped__(fake,message(False))
    assert sup.speed[1]==.25
    sup.invalidate.assert_called_once_with('occlusion speed limit',True)
    fake._publish_command.assert_called_once()
    assert fake.trace.emit.call_args.kwargs['target_limit']==.25


def test_new_dynamic_target_revokes_old_plan():
    o={'id':'new','frame':'world','stamp_basis':'lidar_scan','stamp':10.,'valid_until':10.3,
       'valid':True,'acceleration_std':.4,'forecast_dt':.1,'radius':.2,
       'mean':[1,2,0,0],'covariance':(np.eye(4)*.01).tolist()}
    value=json.loads(message().data); value['obstacles']=[o]
    plan=N(request=N(obstacles=(),static_obstacles=()))
    sup=N(speed=(0.,.4),plan=plan,invalidate=Mock(),stop_command=Mock())
    fake=N(lidar_acceleration_std=.4,lidar_scene=None,get_clock=lambda:N(now=lambda:N(nanoseconds=int(10.1e9))),
           supervisor=sup,occlusion_policy=OcclusionSpeedPolicy(.4,.25,.5),_publish_command=Mock())
    SafeMPC.on_scene.__wrapped__(fake,N(data=json.dumps(value)))
    sup.invalidate.assert_called_once_with('scene changed',True)
    fake._publish_command.assert_called_once()


def test_out_of_order_scene_is_rejected():
    value=json.loads(message().data)
    fake=N(lidar_acceleration_std=.4,lidar_scene=(value,1.),get_clock=lambda:N(now=lambda:N(nanoseconds=int(10.1e9))))
    with patch.object(SafeMPC,'_stop_for_prediction_fault') as stop:
        SafeMPC.on_scene.__wrapped__(fake,message())
    stop.assert_called_once(); assert fake.lidar_scene is None

@pytest.mark.parametrize('safe', [True, False])
def test_changed_static_scene_checks_geometry_before_stopping(safe):
    value=json.loads(message().data)
    value['static_obstacles']=[[1.002,1.,.2]]
    plan=N(request=N(obstacles=(),static_obstacles=((1.,1.,.2),)))
    sup=N(speed=(0.,.4),plan=plan,plan_retained=False,invalidate=Mock(),stop_command=Mock())
    fake=N(lidar_acceleration_std=.4,lidar_scene=None,get_clock=lambda:N(now=lambda:N(nanoseconds=int(10.1e9))),
           supervisor=sup,occlusion_policy=OcclusionSpeedPolicy(.4,.25,.5),_publish_command=Mock(),trace=N(emit=Mock()))
    with patch.object(SafeMPC,'_static_plan_safe',return_value=safe) as check:
        SafeMPC.on_scene.__wrapped__(fake,N(data=json.dumps(value)))
    check.assert_called_once()
    assert sup.invalidate.called is (not safe)
    assert fake._publish_command.called is (not safe)
    assert fake.trace.emit.called is (not safe)


def test_control_cycle_speed_recovery_is_traced_after_visibility_hold():
    fake=N(supervisor=N(speed=(0.,.4),state=None),lidar_scene=None,
           occlusion_policy=OcclusionSpeedPolicy(.4,.25,.5),trace=N(emit=Mock()))
    assert SafeMPC._update_lidar_speed_limit(fake,False,10.,1.)==.25
    assert SafeMPC._update_lidar_speed_limit(fake,True,10.2,1.2)==.25
    assert SafeMPC._update_lidar_speed_limit(fake,True,10.6,1.6)==.4
    assert [c.kwargs['target_limit'] for c in fake.trace.emit.call_args_list]==[.25,.4]
