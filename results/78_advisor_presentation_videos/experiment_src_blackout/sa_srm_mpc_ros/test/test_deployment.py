"""Deployment admission, frame equivalence and real command deadline regression."""
import math
from types import SimpleNamespace
import pytest
from sa_srm_mpc_ros.core import velocity_in_fixed_frame, StateAdapter
from sa_srm_mpc_ros.deployment import require_deployment
from sa_srm_mpc_ros.lease_to_cmd_vel import LeaseCommandGate
from sa_srm_mpc_ros.lease_protocol import ShadowLeaseEncoder


def test_real_admission_does_not_require_gazebo_but_requires_motion_interlocks():
    require_deployment('real', True, False, .3, False, False, {})
    require_deployment('real', False, False, .3, True, True, {})
    for speed, operator, estop in ((.4,True,True),(.3,False,True),(.3,True,False)):
        with pytest.raises(ValueError): require_deployment('real',False,False,speed,operator,estop,{})
    with pytest.raises(ValueError): require_deployment('sim',False,False,.3,True,True,{})


def test_child_twist_equals_fixed_twist_at_rotated_heading():
    q=(0.,0.,math.sin(math.pi/4)*2,math.cos(math.pi/4)*2)
    vx,vy=velocity_in_fixed_frame(.2,0.,*q,'child')
    assert (vx,vy)==pytest.approx((0.,.2))
    a=StateAdapter('odom');b=StateAdapter('odom')
    assert a.update(1.,2.,'odom','base_link',0.,0.,*q,vx,vy).v==pytest.approx(
        b.update(1.,2.,'odom','base_link',0.,0.,*q,0.,.2).v)
    with pytest.raises(ValueError):velocity_in_fixed_frame(.2,0.,0.,0.,0.,0.,'child')


def packet(encoder, now=1.01, v=.2):
    request=SimpleNamespace(state=SimpleNamespace(stamp=1.),epoch=0,plan_id=1)
    return encoder.command(0,now,request,v,.1,1.3)


def test_gate_handshake_deadline_replay_and_estop(monkeypatch):
    monkeypatch.setattr('sa_srm_mpc_ros.lease_protocol.time.monotonic',lambda:10.)
    e=ShadowLeaseEncoder(session=10);g=LeaseCommandGate(enabled=True)
    assert not g.receive(packet(e),1.01,10.)[0]
    assert g.receive(e.zero(0,1.),1.,10.)==(True,'session_zero')
    g.estop_update(False,10.)
    p=packet(e);assert g.receive(p,1.01,10.)[0]
    assert g.command(1.02,10.01)==(.2,.1)
    assert not g.receive(p,1.02,10.01)[0]  # Replay stops, never renews.
    assert g.command(1.02,10.01)==(0.,0.)
    assert g.receive(packet(e),1.01,10.)[0]
    assert g.command(1.11,10.11)==(0.,0.)
    assert g.receive(packet(e),1.01,10.)[0]
    g.estop_update(True,10.01)
    assert g.command(1.02,10.01)==(0.,0.)


def test_gate_defaults_disabled_and_missing_estop_stops(monkeypatch):
    monkeypatch.setattr('sa_srm_mpc_ros.lease_protocol.time.monotonic',lambda:10.)
    for gate in (LeaseCommandGate(),LeaseCommandGate(enabled=True)):
        e=ShadowLeaseEncoder(session=4)
        gate.receive(e.zero(0,1.),1.,10.)
        assert gate.receive(packet(e),1.01,10.)[0]
        assert gate.command(1.02,10.01)==(0.,0.)


def test_gate_rejects_malformed_limits_and_clock_rollback(monkeypatch):
    monkeypatch.setattr('sa_srm_mpc_ros.lease_protocol.time.monotonic',lambda:10.)
    e=ShadowLeaseEncoder(session=4);g=LeaseCommandGate(enabled=True,require_estop=False)
    g.receive(e.zero(0,1.),1.,10.)
    assert not g.receive(packet(e,v=.4),1.01,10.)[0]
    assert not g.receive([float('nan')]*11,1.01,10.)[0]
    assert g.receive(packet(e),1.01,10.)[0]
    assert g.command(1.02,10.01)==(.2,.1)
    assert g.command(.5,10.02)==(0.,0.)
    assert not g.receive(packet(e),1.01,10.03)[0]


def test_odom_scene_flows_through_prediction_and_rejects_frame_mismatch():
    from pathlib import Path
    from sa_srm_mpc_ros.lidar_tracks import LidarTracks
    from sa_srm_mpc_ros.lidar_scene import validate_scene
    from sa_srm_mpc_ros.srm_shadow import align_prediction
    from integration.settings import load_config
    tracks=LidarTracks(acceleration_std=.4,fixed_frame='odom')
    tracks.update(1.,[(2.,0.,.2)])
    scene=tracks.update(1.1,[(2.,0.,.2)])
    scene['static_obstacles']=[]
    obstacles,*_=validate_scene(scene,.4,'odom')
    cfg=load_config(Path(__file__).resolve().parents[2]/'integration_config.yaml')
    assert align_prediction(obstacles[0],1.1,cfg,.4,'odom')['mean_states'].shape==(20,4)
    with pytest.raises(ValueError):validate_scene(scene,.4,'world')
    with pytest.raises(ValueError):align_prediction(obstacles[0],1.1,cfg,.4,'world')


def test_real_ownership_graph_queries_are_rate_limited_and_fault_latched():
    pytest.importorskip('rclpy')
    from sa_srm_mpc_ros.node import SafeMPC
    calls=[]
    h=SimpleNamespace(deployment='real',count_publishers=lambda t:calls.append(t) or 1)
    assert SafeMPC._command_ownership_ok(h,10.)
    assert SafeMPC._command_ownership_ok(h,10.5)
    assert len(calls)==3
    h.count_publishers=lambda t:2
    assert not SafeMPC._command_ownership_ok(h,11.01)
    h.count_publishers=lambda t:1
    assert not SafeMPC._command_ownership_ok(h,12.02)


def test_hold_requires_fresh_scene_clearance_and_zero_output():
    pytest.importorskip('rclpy')
    import numpy as np
    from pathlib import Path
    from integration.settings import load_config
    from sa_srm_mpc_ros.core import Supervisor,State
    from sa_srm_mpc_ros.node import SafeMPC
    cfg=load_config(Path(__file__).resolve().parents[2]/'integration_config.yaml')
    sup=Supervisor(plan_steps=3);sup.observe_clock(1.,10.)
    sup.set_state(State(1.,10.,0.,0.,0.,0.))
    obstacle={'id':'a','frame':'odom','stamp_basis':'lidar_scan','stamp':1.,'valid_until':1.3,
        'forecast_dt':.1,'acceleration_std':.4,'valid':True,'radius':.2,
        'mean':[2.,0.,0.,0.],'covariance':(np.eye(4)*.001).tolist()}
    h=SimpleNamespace(supervisor=sup,goal=(5.,0.),adapter=StateAdapter('odom'),r3_config=cfg,
        lidar_acceleration_std=.4,_scene_for_state=lambda *args:((obstacle,),(),1.3,True))
    assert SafeMPC._stationary_hold_safe(h,1.05,10.05)
    obstacle['mean'][0]=.51
    assert not SafeMPC._stationary_hold_safe(h,1.05,10.05)
    obstacle['mean'][0]=2.
    sup.sent_v=.1
    assert not SafeMPC._stationary_hold_safe(h,1.05,10.05)
    sup.sent_v=0.
    assert not SafeMPC._stationary_hold_safe(h,1.2,10.2)


def test_wall_clock_epoch_lease_does_not_fail_float_cancellation(monkeypatch):
    monkeypatch.setattr('sa_srm_mpc_ros.lease_protocol.time.monotonic',lambda:10.)
    e=ShadowLeaseEncoder(session=20);g=LeaseCommandGate(enabled=True,require_estop=False)
    now=1795774000.01
    request=SimpleNamespace(state=SimpleNamespace(stamp=now-.01),epoch=0,plan_id=1)
    g.receive(e.zero(0,now),now,10.)
    packet=e.command(0,now,request,.2,.1,now+.2)
    assert g.receive(packet,now,10.)[0]
    assert g.command(now+.01,10.01)==(.2,.1)
    assert g.command(now+.11,10.11)==(0.,0.)
