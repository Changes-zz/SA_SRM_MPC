import sys
from pathlib import Path
P=Path(__file__).resolve().parent;sys.path[:0]=[str(P/'experiment_src'),str(P.parents[1])]
import json
from types import SimpleNamespace as N
from unittest.mock import Mock,patch
import numpy as np
import pytest
from integration.solver import objective_scaling
from sa_srm_mpc_ros.lidar_scene_policy import dynamic_supported_static_indices as dedup
from sa_srm_mpc_ros.core import Supervisor,State
from sa_srm_mpc_ros.node import SafeMPC
from sa_srm_mpc_ros.lidar_scene import OcclusionSpeedPolicy

def track(speed=.04,status='active',observed=10.,center=(0.,0.),radius=.21):
 return dict(id='moving',mean=[*center,speed,0.],radius=radius,last_observation_stamp=observed,status=status)

def test_scaling_equivalence_and_defaults():
 v={'objective':70000.,'gradient':np.array([70000.,20.])}
 assert objective_scaling(v,{},.0003)==(1.,.0003)
 assert objective_scaling(v,{'objective_scale_mode':'fixed'},.0003)==(1000.,3e-7)
 scale,tol=objective_scaling(v,{'objective_scale_mode':'auto'},.0003)
 assert scale==pytest.approx(np.linalg.norm(v['gradient'])/100.) and tol==pytest.approx(.0003/scale)
 for bad in ['bad']:
  with pytest.raises(ValueError):objective_scaling(v,{'objective_scale_mode':bad},.0003)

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
 root=P.parent/'67_statistical_eval_framework_20261204/trials/mixed_seed08_nominal'
 req=next(json.loads(l) for l in (root/'controller.jsonl').open() if '"event": "request"' in l and json.loads(l)['plan_id']==219)
 raw=min((json.loads(l) for l in (root/'recording.jsonl').open() if '"type": "raw"' in l),key=lambda x:abs(x['stamp']-req['obstacles'][0]['stamp']))
 assert 5 in dedup([],raw['segment_endpoints'],req['obstacles'],raw['stamp'])[1]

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


@pytest.mark.parametrize('status,accept_status8,elapsed,expected_calls', [
    (0, False, 0., 1),
    (8, True, 0., 1),
    (8, False, .071, 1),
    (8, False, .035, 2),
    (9, False, 0., 1),
])
def test_status8_retry_trigger_and_scale(status, accept_status8, elapsed, expected_calls):
    from integration import solver
    from sa_srm_mpc_ros.srm_shadow import ShadowEngine

    engine = ShadowEngine(P / 'configs/71_fixed/integration_config.yaml')
    options = engine.config['solver']
    options.pop('objective_scale_value', None)
    options['accept_status8'] = accept_status8
    clock = [0.]
    calls = []

    def minimize(fun, x0, *, jac, options, **kwargs):
        calls.append((x0.copy(), options['ftol'], fun(x0), jac(x0).copy()))
        clock[0] = elapsed
        current_status = status if len(calls) == 1 else 0
        return N(x=x0.copy(), fun=calls[-1][2], status=current_status,
                 success=current_status == 0, message='test', nit=1)

    with patch.object(solver, 'minimize', minimize), patch.object(solver, 'perf_counter', lambda: clock[0]):
        result = engine.solver.solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [], np.random.default_rng(1),
                                     static_escape=True)
    assert len(calls) == expected_calls
    assert result.message.startswith(solver.STATUS8_RETRY_MESSAGE) == (expected_calls == 2)
    if expected_calls == 2:
        first, retry = calls
        np.testing.assert_array_equal(first[0], retry[0])
        assert first[1] == retry[1]
        scale = max(1., min(1e6, max(abs(first[2]), np.linalg.norm(first[3])) / 100.))
        assert retry[2] == pytest.approx(first[2] / scale)
        np.testing.assert_allclose(retry[3], first[3] / scale)
        assert result.accepted and result.status == 0 and result.violation <= 1e-6


def test_status8_retry_budget_uses_guarded_incumbent():
    from integration import solver
    from sa_srm_mpc_ros.srm_shadow import ShadowEngine

    engine = ShadowEngine(P / 'configs/71_fixed/integration_config.yaml')
    clock = [0.]
    calls = []

    def minimize(fun, x0, **kwargs):
        calls.append(x0.copy())
        if len(calls) == 2:
            clock[0] = .077
        objective = fun(x0)
        clock[0] = .035
        return N(x=x0.copy(), fun=objective, status=8, success=False, message='test', nit=1)

    with patch.object(solver, 'minimize', minimize), patch.object(solver, 'perf_counter', lambda: clock[0]):
        result = engine.solver.solve([0., 0., 0., 0.], [1., 0.], [0., 0.], [], np.random.default_rng(1),
                                     static_escape=True, online_budget=.0765)
    assert len(calls) == 2
    assert result.accepted and result.status == 9 and not result.solver_success
    assert result.fallback_reason == 'budget_candidate'
    assert result.message.startswith(solver.STATUS8_RETRY_MESSAGE)
    assert result.violation <= 1e-6
