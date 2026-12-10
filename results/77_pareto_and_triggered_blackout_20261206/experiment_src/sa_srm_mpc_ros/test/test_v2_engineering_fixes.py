from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import Mock, patch
import json
import numpy as np
import pytest
from sa_srm_mpc_ros.lidar_scene_policy import dynamic_supported_static_indices as dedup
from sa_srm_mpc_ros.core import Supervisor
from sa_srm_mpc_ros.node import SafeMPC
from sa_srm_mpc_ros.lidar_scene import OcclusionSpeedPolicy

def track(speed=.04,status='active',observed=10.,center=(0.,0.),radius=.21):
 return dict(id='moving',mean=[*center,speed,0.],radius=radius,last_observation_stamp=observed,status=status)


@pytest.mark.parametrize('status,observed',[('coasting',10.),('tentative',10.),('active',9.9)])
def test_nonfresh_never_erases(status,observed):
 assert dedup([(0,0,.03)],[[(-.06,0),(.06,0)]],[track(status=status,observed=observed)],10.)==([],[])


def test_slow_chord_only_and_distinct_static_survives():
 cs=[(0.,0.,.03),(.5,0.,.2),(.8,0.,.2)]
 assert dedup(cs,[[(-.06,0),(.06,0)]],[track()],10.)==([],[0])


def test_slow_wall_attached_and_collinear_survive():
 for segments in [ [[(-.06,0),(.06,0)],[(.06,0),(1.,0)]],
                   [[(-.06,0),(.06,0)],[(.15,0),(1.,0)]],
                   [[(-.06,0),(.06,0)],[(0.,-.5),(0.,.5)]] ]:
  assert dedup([],segments,[track()],10.)==([],[])


def test_fast_rule_is_retained():
 assert dedup([(0,0,.03)],[[(-.06,0),(.06,0)]],[track(.2)],10.)==([0],[0])


def test_mixed_recorded_chord_219():
    segments = [[[2.9984129621255056, -4.029459712112037], [3.942275909801851, -3.987400518633347]], [[2.9992258672022025, 1.053158207468126], [2.999530253391973, 6.96773308162981]], [[2.9997739505091996, 7.000595786282247], [-2.9801893026403956, 6.998932628628936]], [[-7.999030553060438, 7.483949156905714], [-8.00127978340399, 4.360746534306764]], [[-2.002509552222294, 2.0020827208629193], [-1.99805714392443, -1.0334763426874518]], [[-1.2946518690345417, 1.2848357658402023], [-1.198920420777155, 1.3779450415194021]]]
    stamp = 23.767000000000003
    dynamic = [dict(status='active', radius=0.20602381920107238, last_observation_stamp=stamp, mean=[-1.1079035499820864, 1.252537976561353, -0.03711484611114822, 0.016479005075039903])]
    assert 5 in dedup([], segments, dynamic, stamp)[1]


@pytest.mark.parametrize('changed,safe,limit,retain',[(False,True,.25,True),(True,True,.25,False),(False,False,.25,False),(False,True,.10,False)])
def test_speed_transition(changed,safe,limit,retain):
 sup=Supervisor(dt=.1,speed=(0.,.28),acceleration=(-1.,1.),expiry_margin=0.,plan_steps=3)
 state=N(v=.28);sup.state=state;sup.v_cmd=.28;sup.sent_v=.28
 plan=N(request=N(obstacles=(),static_obstacles=(),state=N(stamp=10.),prediction_deadline=10.3,plan_id=7))
 sup.plan=plan
 obs=[]
 if changed:
  obs=[dict(id='new',frame='world',stamp_basis='lidar_scan',stamp=10.,valid_until=10.3,valid=True,acceleration_std=.4,forecast_dt=.1,radius=.2,mean=[1,2,.1,0],covariance=(np.eye(4)*.01).tolist())]
 msg=N(data=json.dumps(dict(frame='world',stamp_basis='lidar_scan',stamp=10.,valid_until=10.3,valid=True,visibility_complete=False,obstacles=obs,static_obstacles=[])))
 fake=N(lidar_acceleration_std=.4,lidar_scene=None,get_clock=lambda:N(now=lambda:N(nanoseconds=int(10.1e9))),supervisor=sup,occlusion_policy=OcclusionSpeedPolicy(.28,limit,.5),_publish_command=Mock(),trace=N(emit=Mock()),last_request_stamp=10.,deployment='sim')
 with patch.object(SafeMPC,'_static_plan_safe',return_value=safe),patch.object(SafeMPC,'_reachable_lidar_limit',return_value=limit):
  SafeMPC.on_scene.__wrapped__(fake,msg)
 assert (sup.plan is plan)==retain
 assert (sup.state is state)==retain
 if retain:
  assert sup.v_cmd<=limit and fake.last_request_stamp is None and not fake._publish_command.called
  assert fake._plan_verified is False
  assert fake.trace.emit.call_args.args[0]=='lidar_speed_limit_clamped'
 else:assert fake._publish_command.called and sup.v_cmd==0.


@pytest.mark.parametrize('expired,state_missing',[(True,False),(False,True)])
def test_expired_or_missing_state_cannot_clamp(expired,state_missing):
 sup=Supervisor(speed=(0.,.28));sup.state=None if state_missing else N(v=.28);sup.v_cmd=.28
 plan=N(request=N(state=N(stamp=10.),prediction_deadline=10.3));sup.plan=plan
 assert not sup.clamp_minor_speed_limit(plan,.25,10.31 if expired else 10.1)


def test_mainline_config_defaults():
    import yaml
    root = Path(__file__).resolve().parents[2]
    config = yaml.safe_load((root / 'integration_config.yaml').read_text())
    assert config['solver']['objective_scale_mode'] == 'status8_retry'
    assert config['solver']['objective_scale_target'] == 100.0
    for name in ('lidar_wall_dynamic.yaml', 'lidar_walls.yaml', 'lidar_real.yaml'):
        config = yaml.safe_load((root / 'sa_srm_mpc_gazebo/config' / name).read_text())
        params = config['bridge']
        assert params['segment_spacing'] == 0.40
        assert params['max_static'] == 64
