import numpy as np
import pytest
from sa_srm_mpc_ros.lidar_scene import scene_for_state, validate_scene, OcclusionSpeedPolicy


def scene():
    return {'frame':'world','stamp_basis':'lidar_scan','stamp':10.,'valid_until':10.3,'valid':True,
            'visibility_complete':True,'obstacles':[],'static_obstacles':[]}


def obs():
    return {'id':'a','frame':'world','stamp_basis':'lidar_scan','stamp':10.,'valid_until':10.3,
            'valid':True,'acceleration_std':.4,'forecast_dt':.1,'radius':.2,
            'mean':[1,2,0,0],'covariance':(np.eye(4)*.01).tolist()}


def test_empty_scene_has_deadline_and_static():
    assert scene_for_state(scene(),20.,10.1,10.1,20.1,.4)==((),(),10.3,True)
    s={**scene(),'obstacles':[obs()]};assert len(validate_scene(s,.4)[0])==1


@pytest.mark.parametrize('change', [dict(valid=False),dict(stamp=float('nan')),dict(visibility_complete='true'),dict(static_obstacles=[[0,0,-1]])])
def test_invalid_scene_fails_closed(change):
    with pytest.raises((ValueError,TypeError)):validate_scene({**scene(),**change},.4)


def test_q_duplicate_and_stale_rejected():
    with pytest.raises(ValueError):validate_scene({**scene(),'obstacles':[obs()]},.05)
    with pytest.raises(ValueError):validate_scene({**scene(),'obstacles':[obs(),obs()]},.4)
    with pytest.raises(ValueError):scene_for_state(scene(),20.,10.1,10.1,20.3,.4)
    with pytest.raises(ValueError):scene_for_state(scene(),20.,9.9,10.1,20.1,.4)


def test_speed_hold():
    p=OcclusionSpeedPolicy(.4,.25,.5)
    assert p.update(True,0)==.4
    assert p.update(False,1)==.25
    assert p.update(True,1.49)==.25
    assert p.update(True,1.5)==.4


def test_speed_limit_ramp_is_dynamically_reachable_and_hits_target():
    from sa_srm_mpc_ros.lidar_scene import reachable_speed_limit
    assert reachable_speed_limit(.25,.4,.38,-1.,.1) == pytest.approx(.285)
    assert reachable_speed_limit(.25,.4,.28,-1.,.1) == pytest.approx(.25)
    assert reachable_speed_limit(.25,.4,.40,-1.,.1) == pytest.approx(.305)
