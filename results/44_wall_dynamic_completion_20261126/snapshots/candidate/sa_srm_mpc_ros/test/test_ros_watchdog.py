"""Test node-level immediate zero publishing without starting ROS or a robot."""
from dataclasses import replace
from types import SimpleNamespace
import json
import pytest
pytest.importorskip('rclpy')

from sa_srm_mpc_ros import node as adapter
from sa_srm_mpc_ros.core import State, StateAdapter, Supervisor, Result, WorkerRecovery


class FakePublisher:
    def __init__(self):self.sent=[]
    def publish(self, msg):self.sent.append((msg.linear.x,msg.angular.z))


class FakeTrace:
    def __init__(self):self.events=[]
    def emit(self,event,**values):self.events.append((event,values))


class FakeLeasePublisher:
    def __init__(self): self.sent=[]
    def publish(self, msg): self.sent.append(list(msg.data))


class Harness:
    def __init__(self,now,worker_result=None):
        self.now=now;self.supervisor=Supervisor(state_age=.2);self.supervisor.observe_clock(1.,10.)
        self.supervisor.set_state(State(1.,10.,0.,0.,0.,.4))
        request=self.supervisor.request(1.,10.,(5.,3.))
        assert self.supervisor.accept(Result(request,True,True,.6,.2,.01),1.,10.01)
        assert self.supervisor.tick(1.05,10.05)[0]>0
        self.worker=SimpleNamespace(poll=lambda:worker_result)
        self.publisher=FakePublisher();self.trace=FakeTrace()
        self.lease_publisher=FakeLeasePublisher();self.lease_encoder=adapter.ShadowLeaseEncoder(session=10)
        self.shadow_mode=False
        self.stop_on_plan_switch=True
        self.goal_latched=False
        self.recovery=WorkerRecovery(); self.planar_speed=.4; self.planar_speed_stamp=1.
        self.request_in_flight=False
    def get_clock(self):return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(self.now*1e9)))
    def count_publishers(self,topic):return 1
    def _update_clock(self,ros,steady):return self.supervisor.observe_clock(ros,steady)
    def _publish_command(self,*args,**kwargs):return adapter.SafeMPC._publish_command(self,*args,**kwargs)
    def _submit_due(self,*args,**kwargs):pass
    def _retained_plan_safe(self):return False


def test_watchdog_publishes_zero_between_regular_ticks(monkeypatch):
    h=Harness(1.09);monkeypatch.setattr(adapter.time,'monotonic',lambda:10.09)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent==[(0.,0.)]
    assert h.supervisor.plan is None
    assert h.trace.events[1][0]=='watchdog_stop'


def test_motion_waits_for_driver_zero_acknowledgement(monkeypatch):
    h = Harness(1.05)
    h.supervisor.plan_steps = 3
    h.lease_armed = False
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.05)
    plan = h.supervisor.plan
    assert h._publish_command(1.05, .1, .2, plan)[:2] == (0., 0.)
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    # A different session cannot arm this controller.
    event = {'event': 'receive', 'reason': 'session_zero', 'session': 999, 'epoch': h.supervisor.epoch}
    adapter.SafeMPC.on_drive_event(h, SimpleNamespace(data=json.dumps(event)))
    assert not h.lease_armed
    event['session'] = h.lease_encoder.session
    adapter.SafeMPC.on_drive_event(h, SimpleNamespace(data=json.dumps(event)))
    assert h.lease_armed
    assert h._publish_command(1.05, .1, .2, plan)[:2] == (.1, .2)
    event['reason'] = 'unarmed_session'
    adapter.SafeMPC.on_drive_event(h, SimpleNamespace(data=json.dumps(event)))
    assert not h.lease_armed


def test_rejected_result_stops_old_command_immediately(monkeypatch):
    h=Harness(1.06)
    req=h.supervisor.request(1.05,10.05,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,False,False,0.,0.,.01,message='failed'))
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.06)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent==[(0.,0.)]
    assert h.supervisor.plan is None
    assert h.trace.events[1][0]=='result_rejection_stop'


def test_new_plan_does_not_extend_previous_command(monkeypatch):
    h=Harness(1.06)
    req=h.supervisor.request(1.05,10.05,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,True,True,.3,.1,.01))
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.06)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent==[(0.,0.)]
    assert h.supervisor.plan.request.plan_id==req.plan_id
    assert h.trace.events[1][0]=='plan_switch_stop'


def test_accepted_plan_publishes_new_lease_before_next_tick(monkeypatch):
    h=Harness(1.06)
    h.supervisor.plan_steps=3
    old = h.supervisor.plan.request
    previously_sent_v = h.supervisor.sent_v
    previous_acceleration = h.supervisor.previous[0]
    previous_update_time = h.supervisor.sent_ros
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    req=h.supervisor.request(1.05,10.05,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,True,True,.3,.1,.01,controls=((.3,.1),)*3))
    h.stop_on_plan_switch=False
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.06)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent == [(0., 0.)]
    lease = h.lease_publisher.sent[-1]
    assert lease[3] == req.plan_id
    assert lease[5:7] == pytest.approx([1.06, 1.16])
    assert lease[7] == pytest.approx(previously_sent_v) and lease[8] == pytest.approx(.1)
    assert h.supervisor.previous == pytest.approx((previous_acceleration, .1))
    assert h.supervisor.sent_ros == previous_update_time
    assert old.state.stamp + h.supervisor.dt == pytest.approx(1.1)
    assert h.supervisor.plan.request.plan_id == req.plan_id
    h.supervisor.tick(1.10, 10.10)
    assert h.supervisor.previous[0] == pytest.approx((h.supervisor.sent_v-previously_sent_v)/.05)


def test_pending_new_state_does_not_supersede_running_solve():
    h = Harness(1.06)
    submitted = []
    h.worker = SimpleNamespace(submit=submitted.append)
    h.goal = (5., 3.)
    h.last_request_stamp = None
    adapter.SafeMPC._submit_due(h, 1.01, 10.01, True, True)
    first = submitted[0]
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    adapter.SafeMPC._submit_due(h, 1.06, 10.06, True, True)
    assert len(submitted) == 1 and h.supervisor.last_request == first.plan_id
    assert h.supervisor.accept(Result(first, True, True, .2, .1, .02), 1.06, 10.06)
    h.request_in_flight = False
    adapter.SafeMPC._submit_due(h, 1.06, 10.06, True, True)
    assert len(submitted) == 2 and submitted[-1].state.stamp == 1.05


def test_rejected_plan_still_stops_immediately_in_driver_guarded_mode(monkeypatch):
    h=Harness(1.06)
    h.stop_on_plan_switch=False
    req=h.supervisor.request(1.05,10.05,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,False,False,0.,0.,.01,message='failed'))
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.06)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent == [(0.,0.)]
    assert h.lease_publisher.sent[-1][7:9] == [0.,0.]
    assert h.supervisor.plan is None


@pytest.mark.parametrize('topic', ['/jackal/cmd_vel', '/sa_srm_mpc/leased_cmd'])
def test_competing_publisher_on_either_control_topic_stops(monkeypatch, topic):
    h = Harness(1.06)
    h.count_publishers = lambda name: 2 if name == topic else 1
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent == [(0., 0.)]
    assert h.supervisor.plan is None


def test_nonzero_lease_uses_issue_time_and_twist_is_always_zero(monkeypatch):
    h = Harness(1.06)
    h.supervisor.plan_steps = 3
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    plan = h.supervisor.plan
    v, omega, _ = h._publish_command(1.06, .1, .2, plan)
    lease = h.lease_publisher.sent[-1]
    assert (v, omega) == (.1, .2)
    assert lease[3] == plan.request.plan_id and lease[5:7] == pytest.approx([1.06, 1.16])
    assert lease[7:9] == [.1, .2]
    assert h.publisher.sent == [(0., 0.)]


def test_short_remaining_prediction_defers_refresh_without_extending_lease(monkeypatch):
    h = Harness(1.11)
    h.supervisor.plan_steps = 3
    old = h.supervisor.plan
    h.supervisor.plan = replace(old, request=replace(old.request, prediction_deadline=1.2),
                                controls=((old.a, old.omega),)*3)
    before = h.supervisor.sent_v
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.11)
    adapter.SafeMPC.on_tick(h)
    assert h.lease_publisher.sent == []
    assert h.supervisor.sent_v == before
    assert any(event == 'lease_refresh_deferred' for event, _ in h.trace.events)


def test_prediction_expiry_tick_stops_and_starts_stable_hold(monkeypatch):
    h = Harness(1.21)
    h.supervisor.plan_steps = 3
    h.supervisor.expiry_margin = 0.
    old = h.supervisor.plan
    h.supervisor.plan = replace(old, request=replace(old.request, prediction_deadline=1.2),
                                controls=((old.a, old.omega),)*3)
    h.supervisor.set_state(State(1.2, 10.2, 0., 0., 0., .1))
    h.last_reason = None
    h.get_logger = lambda: SimpleNamespace(info=lambda message: None)
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.21)
    adapter.SafeMPC.on_tick(h)
    assert h.recovery.active and h.supervisor.plan is None
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    assert any(event == 'prediction_recovery_started' for event, _ in h.trace.events)


def test_explicit_invalid_prediction_immediately_revokes_active_plan(monkeypatch):
    h = Harness(1.06)
    h.r3_obstacles = {}
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_obstacle(h, '/obstacle', SimpleNamespace(data='{"id":"a","valid":false}'))
    assert h.supervisor.plan is None and h.recovery.active
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]


def test_retained_plan_is_stopped_on_new_or_malformed_observation(monkeypatch):
    for data in ('{"id":"a","valid":true,"stamp":1.01}', 'not json'):
        h = Harness(1.06)
        obs = {'id': 'a', 'valid': True, 'stamp': 1.0}
        h.supervisor.plan = replace(h.supervisor.plan,
                                    request=replace(h.supervisor.plan.request, obstacles=(obs,)))
        h.supervisor.plan_retained = True
        h.r3_obstacles = {}
        monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
        adapter.SafeMPC.on_obstacle(h, '/obstacle', SimpleNamespace(data=data))
        assert h.supervisor.plan is None and h.recovery.active == (data == 'not json')
        assert h.lease_publisher.sent[-1][7:9] == [0., 0.]


def test_line_search_failure_keeps_only_unchanged_prior_prediction(monkeypatch):
    h = Harness(1.06)
    h.supervisor.plan_steps = 3
    obs = {'id': 'a', 'valid': True, 'stamp': 1., 'valid_until': 1.3}
    old = h.supervisor.plan
    old = replace(old, request=replace(old.request, obstacles=(obs,), prediction_deadline=1.3),
                  controls=((.6, .2),)*3)
    h.supervisor.plan = old
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    req = replace(h.supervisor.request(1.05, 10.05, (5., 3.)), obstacles=(obs,), prediction_deadline=1.3)
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, False, 0., 0., .01, status=8,
                                fallback_reason='solver_failure', first_step_slack=0.))
    h.avoidance_topics = ('/obstacle',)
    h.first_step_slack_limit = .02
    h._obstacles_for_state = lambda *args: (obs,)
    h._retained_plan_safe = lambda: True
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert h.supervisor.plan is old and not h.recovery.active
    assert not h.lease_publisher.sent
    assert any(event == 'failed_replacement_retained' for event, _ in h.trace.events)


def test_retained_plan_identity_is_rechecked_at_publication(monkeypatch):
    h = Harness(1.06)
    plan = h.supervisor.plan
    h.supervisor.plan_retained = True
    h._retained_plan_safe = lambda: True
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    other = replace(plan, request=replace(plan.request, plan_id=plan.request.plan_id+1))
    v, omega, _ = h._publish_command(1.06, .1, .2, other)
    assert (v, omega) == (0., 0.)
    assert h.supervisor.plan is None
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]


def test_recheck_refuses_when_active_plan_changes_during_validation(monkeypatch):
    from integration.settings import load_config
    from sa_srm_mpc_ros import srm_shadow
    h = Harness(1.06)
    h.supervisor.plan_steps = 3
    obs = {'id': 'a', 'stamp': 1., 'valid_until': 1.3}
    h.r3_config = load_config()
    h._obstacles_for_state = lambda *args: (obs,)
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    def switch(*args):
        h.supervisor.plan = replace(h.supervisor.plan,
                                    request=replace(h.supervisor.plan.request, plan_id=99))
        return {'safe': True, 'min_margin': 1., 'times': [1.06], 'end': 1.3}
    monkeypatch.setattr(srm_shadow, 'recheck_remaining_plan', switch)
    assert not adapter.SafeMPC._retained_plan_safe(h)


def test_changed_safe_posterior_can_retain_but_new_near_posterior_stops(monkeypatch):
    import json
    import numpy as np
    from integration.settings import load_config
    h = Harness(1.06)
    h.supervisor.plan_steps = 3
    old_obs = {'id': 'a', 'frame': 'world', 'stamp': 1., 'valid_until': 1.4,
               'stamp_basis': 'gazebo_world_update', 'valid': True, 'acceleration_std': .05,
               'forecast_dt': .1, 'mean': [3., 0., 0., 0.], 'covariance': (np.eye(4)*.0001).tolist()}
    h.supervisor.plan = replace(h.supervisor.plan,
        request=replace(h.supervisor.plan.request, obstacles=(old_obs,), prediction_deadline=1.3),
        controls=((.6, .2),)*3)
    old_plan = h.supervisor.plan
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    new_obs = {**old_obs, 'stamp': 1.02, 'mean': [2.9, 0., 0., 0.]}
    req = replace(h.supervisor.request(1.05, 10.05, (5., 3.)), obstacles=(new_obs,), prediction_deadline=1.4)
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, False, 0., 0., .01, status=8,
        fallback_reason='solver_failure', first_step_slack=0.))
    h.avoidance_topics = ('/obstacle',)
    h.r3_obstacles = {'/obstacle': (new_obs, 10.05)}
    h.r3_config = load_config()
    h.first_step_slack_limit = .02
    h._obstacles_for_state = lambda *args: adapter.SafeMPC._obstacles_for_state(h, *args)
    h._retained_plan_safe = lambda: adapter.SafeMPC._retained_plan_safe(h)
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert h.supervisor.plan is old_plan and not h.recovery.active
    assert any(event == 'retained_plan_recheck' for event, _ in h.trace.events)
    near = {**new_obs, 'stamp': 1.05, 'mean': [.52, 0., 0., 0.]}
    adapter.SafeMPC.on_obstacle(h, '/obstacle', SimpleNamespace(data=json.dumps(near)))
    assert h.supervisor.plan is None and not h.recovery.active
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]


def test_future_observation_stops_retained_plan_without_revoking_inflight_result(monkeypatch):
    import numpy as np
    from integration.settings import load_config
    h = Harness(1.06)
    h.supervisor.plan_steps = 3
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    obs = {'id': 'a', 'frame': 'world', 'stamp': 1.02, 'valid_until': 1.4,
           'stamp_basis': 'gazebo_world_update', 'valid': True, 'acceleration_std': .05,
           'forecast_dt': .1, 'mean': [3., 0., 0., 0.], 'covariance': (np.eye(4)*.0001).tolist()}
    h.supervisor.plan = replace(h.supervisor.plan,
        request=replace(h.supervisor.plan.request, obstacles=(obs,), prediction_deadline=1.3),
        controls=((.6, .2),)*3)
    h.supervisor.plan_retained = True
    h.r3_config = load_config()
    h.avoidance_topics = ('/obstacle',)
    h.r3_obstacles = {'/obstacle': (obs, 10.05)}
    h._obstacles_for_state = lambda *args: adapter.SafeMPC._obstacles_for_state(h, *args)
    h._retained_plan_safe = lambda: adapter.SafeMPC._retained_plan_safe(h)
    req = replace(h.supervisor.request(1.05, 10.05, (5., 3.)), obstacles=(obs,), prediction_deadline=1.4)
    h.request_in_flight = True
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_obstacle(h, '/obstacle', SimpleNamespace(data=json.dumps({**obs, 'stamp': 1.055})))
    assert h.supervisor.plan is None and not h.recovery.active
    assert h.supervisor.revoked < req.plan_id
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    h.worker = SimpleNamespace(poll=lambda: Result(req, True, True, .3, .1, .01, controls=((.3, .1),)*3))
    adapter.SafeMPC.on_result(h)
    assert h.supervisor.plan is not None and h.supervisor.plan.request.plan_id == req.plan_id
    assert not h.recovery.active


def test_retained_recheck_keeps_recovery_for_actually_stale_prediction(monkeypatch):
    h = Harness(1.4)
    h.supervisor.plan_retained = True
    h.avoidance_topics = ('/obstacle',)
    obs = {'id': 'a', 'valid': True, 'frame': 'world', 'stamp_basis': 'gazebo_world_update',
           'stamp': 1.0, 'valid_until': 1.2}
    h.r3_obstacles = {'/obstacle': (obs, 10.0)}
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.4)
    adapter.SafeMPC._stop_for_retained_recheck(h, 1.4, 10.4)
    assert h.supervisor.plan is None and h.recovery.active
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]


def test_expired_plan_fails_closed_before_publication(monkeypatch):
    h = Harness(1.11)
    plan = h.supervisor.plan
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.11)
    assert h._publish_command(1.11, .1, .2, plan)[:2] == (0., 0.)
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    assert h.supervisor.plan is None


def test_motion_requires_isolated_loopback_simulation():
    good = {'ROS_DOMAIN_ID': '228', 'ROS_LOCALHOST_ONLY': '1',
            'GAZEBO_MASTER_URI': 'http://127.0.0.1:14592'}
    adapter.require_isolated_simulation(False, True, good)
    for bad in ({**good, 'ROS_LOCALHOST_ONLY': '0'}, {**good, 'ROS_DOMAIN_ID': '0'}, {**good, 'ROS_DOMAIN_ID': '233'},
                {**good, 'GAZEBO_MASTER_URI': 'http://192.168.1.2:11345'}):
        with pytest.raises(ValueError): adapter.require_isolated_simulation(False, True, bad)
    with pytest.raises(ValueError): adapter.require_isolated_simulation(False, False, good)


def test_fresh_state_requests_overlap_without_changing_model_interval():
    assert adapter.request_due(1., None, .1)
    assert adapter.request_due(1.034, 1., .1)
    assert adapter.request_due(1.068, 1., .1)
    assert not adapter.request_due(1., 1., .1)
    assert not adapter.request_due(.99, 1., .1)


def test_nonblocking_request_requires_fresh_state_and_valid_clock():
    h = Harness(1.06)
    submitted = []
    h.worker = SimpleNamespace(submit=submitted.append)
    h.goal_latched = False
    h.goal = (5., 3.)
    h.last_request_stamp = .93
    adapter.SafeMPC._submit_due(h, 1.06, 10.06, False, True)
    assert submitted == []
    adapter.SafeMPC._submit_due(h, 1.06, 10.06, True, True)
    assert len(submitted) == 1 and submitted[0].state.stamp == 1.
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    adapter.SafeMPC._submit_due(h, 1.06, 10.06, True, True)
    assert len(submitted) == 1
    h.request_in_flight = False
    adapter.SafeMPC._submit_due(h, 1.06, 10.06, True, True)
    assert len(submitted) == 2 and submitted[-1].state.stamp == 1.05


def test_node_adapts_gazebo_world_twist_without_retimestamping():
    msg=SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1,nanosec=0),frame_id='world'),
        child_frame_id='base_link',
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=2.,y=3.),
            orientation=SimpleNamespace(x=0.,y=0.,z=2**-.5,w=2**-.5))),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=.2,y=-.03))))
    h=SimpleNamespace(odom_buffer=SimpleNamespace(ready=lambda now:[(msg,10.)]),
                      odom_velocity_frame='world',adapter=StateAdapter(),
                      supervisor=Supervisor(),trace=FakeTrace(),recovery=WorkerRecovery())
    adapter.SafeMPC.drain_odom(h,1.01)
    assert h.supervisor.state.v == pytest.approx(-.03)
    assert h.supervisor.state.stamp == 1.
    assert h.supervisor.state.received == 10.


def test_expiring_old_plan_stops_then_accepts_fresh_replacement(monkeypatch):
    h = Harness(1.1)
    h.supervisor.set_state(State(1.08, 10.08, 0., 0., 0., .4))
    new = h.supervisor.request(1.08, 10.08, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(new, True, True, .3, .1, .01))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.1)
    adapter.SafeMPC.on_result(h)
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    assert h.supervisor.plan.request.plan_id == new.plan_id


def test_expiring_old_plan_cannot_accept_stale_replacement(monkeypatch):
    h = Harness(1.3)
    new = h.supervisor.request(1.05, 10.05, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(new, True, True, .3, .1, .01))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.3)
    adapter.SafeMPC.on_result(h)
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    assert h.supervisor.plan is None


def test_ready_replacement_admitted_before_old_deadline_guard(monkeypatch):
    h=Harness(1.101)
    h.supervisor.plan_steps=3
    h.supervisor.expiry_margin=0.
    h.supervisor.set_state(State(1.08,10.08,0.,0.,0.,.4))
    req=h.supervisor.request(1.08,10.08,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,True,True,.3,.1,.01,controls=((.3,.1),)*3))
    h.stop_on_plan_switch=False
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.101)
    adapter.SafeMPC.on_result(h)
    assert h.supervisor.plan.request.plan_id == req.plan_id
    assert not any(e=='watchdog_stop' for e,_ in h.trace.events)
    assert h.lease_publisher.sent[-1][5:7] == pytest.approx([1.101,1.201])


def test_failed_worker_holds_new_plans_until_stable_feedback(monkeypatch):
    h=Harness(1.06);h.stop_on_plan_switch=False
    req=h.supervisor.request(1.05,10.05,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,False,False,0.,0.,.01,message='worker timeout'))
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.06)
    adapter.SafeMPC.on_result(h)
    assert h.recovery.active and h.supervisor.plan is None
    for i in range(110):
        steady=10.07+i*.01; ros=1.07+i*.01
        ros=int(ros*1e9)*1e-9
        h.now=ros;h.supervisor.set_state(State(ros,steady,0.,0.,0.,0.))
        h.planar_speed=0.;h.planar_speed_stamp=ros
        h.recovery.observe({'event_seq':i+1,'steady':steady,'event':'wheel_apply',
            'wheel_enabled':False,'zero_joint_targets_issued':True,'zero_joint_targets_accepted':True},steady)
        req=h.supervisor.request(ros,steady,(5.,3.))
        h.worker=SimpleNamespace(poll=lambda req=req:Result(req,True,True,.3,.1,.01))
        monkeypatch.setattr(adapter.time,'monotonic',lambda steady=steady:steady)
        adapter.SafeMPC.on_result(h)
        if not h.recovery.active:
            assert i>=100
            break
        assert h.supervisor.plan is None
        assert all(lease[7] == 0. and lease[8] == 0. for lease in h.lease_publisher.sent)
    else:
        pytest.fail('healthy worker did not recover after stable stop')


@pytest.mark.parametrize('status,success', [(8, False), (9, False), (0, True)])
def test_ordinary_slsqp_failure_stops_without_worker_recovery_hold(monkeypatch, status, success):
    h = Harness(1.06)
    h.stop_on_plan_switch = False
    h.avoidance_topics = ('/obstacle',)
    h._obstacles_for_state = lambda *args: ()
    h.first_step_slack_limit = .02
    req = h.supervisor.request(1.05, 10.05, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, success, 0., 0., .01,
        status=status, fallback_reason='solver_failure', first_step_slack=0.))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert not h.recovery.active and h.supervisor.plan is None
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    # A healthy, fresh replacement is not held for one second.
    h.now = 1.07
    h.supervisor.set_state(State(1.07, 10.07, 0., 0., 0., .4))
    req = h.supervisor.request(1.07, 10.07, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(req, True, True, .3, .1, .01))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.07)
    adapter.SafeMPC.on_result(h)
    assert not h.recovery.active and h.supervisor.plan.request.plan_id == req.plan_id


def test_ordinary_slsqp_failure_does_not_cancel_existing_worker_hold(monkeypatch):
    h = Harness(1.06)
    h.avoidance_topics = ('/obstacle',)
    h.recovery.trigger()
    req = h.supervisor.request(1.05, 10.05, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, False, 0., 0., .01,
        status=8, fallback_reason='solver_failure', first_step_slack=0.))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert h.recovery.active and h.supervisor.plan is None


def test_next_submission_uses_fresh_time_after_slow_failure_handling(monkeypatch):
    h = Harness(1.06)
    h.supervisor.state_age = .1
    h.avoidance_topics = ('/obstacle',)
    h.first_step_slack_limit = .02
    h._obstacles_for_state = lambda *args: ()
    now = [10.06]
    def slow_recheck():
        now[0] = 10.18
        h.now = 1.18
        return False
    h._retained_plan_safe = slow_recheck
    req = h.supervisor.request(1.05, 10.05, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, False, 0., 0., .01,
        status=8, fallback_reason='solver_failure', first_step_slack=0.))
    calls = []
    h._submit_due = lambda *args: calls.append(args)
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: now[0])
    adapter.SafeMPC.on_result(h)
    assert calls and calls[-1][:2] == pytest.approx((1.18, 10.18))
    assert not h.supervisor.fresh(*calls[-1][:2])


def test_retained_plan_recheck_runs_once_per_input_update_and_invalidates_on_new_odom_or_obstacle(monkeypatch):
    import json
    import numpy as np
    from integration.settings import load_config
    h = Harness(1.06)
    h.supervisor.plan_steps = 3
    obs = {'id': 'a', 'frame': 'world', 'stamp': 1., 'valid_until': 1.4,
           'stamp_basis': 'gazebo_world_update', 'valid': True, 'acceleration_std': .05,
           'forecast_dt': .1, 'mean': [3., 0., 0., 0.], 'covariance': (np.eye(4) * .0001).tolist()}
    h.supervisor.plan = replace(h.supervisor.plan,
        request=replace(h.supervisor.plan.request, obstacles=(obs,), prediction_deadline=1.3),
        controls=((.6, .2),) * 3)
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    req = replace(h.supervisor.request(1.05, 10.05, (5., 3.)), obstacles=(obs,), prediction_deadline=1.4)
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, False, 0., 0., .01, status=8,
        fallback_reason='solver_failure', first_step_slack=0.))
    h.avoidance_topics = ('/obstacle',)
    h.r3_obstacles = {'/obstacle': (obs, 10.05)}
    h.r3_config = load_config()
    h.first_step_slack_limit = .02
    h._obstacles_for_state = lambda *args: adapter.SafeMPC._obstacles_for_state(h, *args)
    calls = []
    def counting_recheck():
        calls.append(h.now)
        return adapter.SafeMPC._retained_plan_safe(h)
    h._retained_plan_safe = counting_recheck
    h.get_logger = lambda: SimpleNamespace(info=lambda message: None)
    h.last_reason = None
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert h.supervisor.plan_retained and len(calls) == 1
    # Unchanged state/obstacle at on_tick: recheck must NOT run again (neither in on_tick nor _publish_command).
    adapter.SafeMPC.on_tick(h)
    assert len(calls) == 1 and h.lease_publisher.sent[-1][7] > 0.
    # New safe obstacle arrives between ticks -> immediately verified once, then on_tick reuses cache.
    obs2 = {**obs, 'stamp': 1.03, 'mean': [2.95, 0., 0., 0.]}
    adapter.SafeMPC.on_obstacle(h, '/obstacle', SimpleNamespace(data=json.dumps(obs2)))
    assert len(calls) == 2 and h._plan_verified
    adapter.SafeMPC.on_tick(h)
    assert len(calls) == 2
    # New odometry arrives -> marks plan dirty so the next verification gate runs once.
    msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=80_000_000), frame_id='world'),
        child_frame_id='base_link',
        pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=.02, y=0.),
            orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))),
        twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=.4, y=0.))))
    h.odom_buffer = SimpleNamespace(ready=lambda now: [(msg, 10.08)])
    h.odom_velocity_frame = 'world'
    h.adapter = StateAdapter()
    h.now = 1.08
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.08)
    adapter.SafeMPC.drain_odom(h, 1.08)
    assert not h._plan_verified
    adapter.SafeMPC.on_tick(h)
    assert len(calls) == 3 and h._plan_verified


@pytest.mark.parametrize('ros,steady', [(1.06, 10.06), (1.04, 10.1)])
def test_retained_cache_is_rechecked_when_prediction_or_receipt_expires(ros, steady):
    h = Harness(1.04)
    h._plan_verified = True
    h._verified_until = 1.15
    h._verified_steady_until = 10.1
    calls = []
    h._retained_plan_safe = lambda: calls.append(True) or False
    assert not adapter.SafeMPC._ensure_retained_plan_safe(h, ros, steady)
    assert calls == [True] and not h._plan_verified


@pytest.mark.parametrize('guard', ['first_step_slack_guard', 'first_step_mean_gap_guard', 'status8_repair_guard', 'static_hard_floor_guard'])
def test_safety_guard_rejection_stops_without_worker_recovery_hold(monkeypatch, guard):
    h = Harness(1.06)
    h.stop_on_plan_switch = False
    h.avoidance_topics = ('/obstacle',)
    h._obstacles_for_state = lambda *args: ()
    h.first_step_slack_limit = .02
    req = h.supervisor.request(1.05, 10.05, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, True, 0., 0., .02,
        status=0, fallback_reason=guard, first_step_slack=.05))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert not h.recovery.active and h.supervisor.plan is None
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    assert any(event == 'safety_guard_stop' and data['fallback_reason'] == guard
               for event, data in h.trace.events)
    # Existing worker hold is preserved across safety-guard rejections.
    h.recovery.trigger()
    req2 = h.supervisor.request(1.06, 10.06, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(req2, False, True, 0., 0., .02,
        status=0, fallback_reason=guard, first_step_slack=.05))
    adapter.SafeMPC.on_result(h)
    assert h.recovery.active


def test_accept_rejection_distinguishes_prediction_expiry_from_solve_timeout(monkeypatch):
    h = Harness(1.06)
    h.stop_on_plan_switch = False
    h.avoidance_topics = ('/obstacle',)
    h.supervisor.invalidate('no plan')
    req = replace(h.supervisor.request(1.05, 10.05, (5., 3.)), prediction_deadline=1.12)
    h.worker = SimpleNamespace(poll=lambda: Result(req, True, True, .2, 0., .02, controls=((.2, 0.),) * 3))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert not h.recovery.active and h.supervisor.plan is None
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    # A completed but late solve is rejected without treating the worker as dead.
    h.now = 1.07
    h.supervisor.set_state(State(1.07, 10.07, 0., 0., 0., .4))
    req2 = replace(h.supervisor.request(1.07, 10.07, (5., 3.)), prediction_deadline=1.3)
    h.worker = SimpleNamespace(poll=lambda: Result(req2, True, True, .2, 0., .15, controls=((.2, 0.),) * 3))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.09)
    adapter.SafeMPC.on_result(h)
    assert not h.recovery.active and h.supervisor.plan is None
    assert any(event == 'completed_solve_late' for event, _ in h.trace.events)


def test_worker_process_fault_status_negative_still_triggers_recovery(monkeypatch):
    h = Harness(1.06)
    h.avoidance_topics = ('/obstacle',)
    req = h.supervisor.request(1.05, 10.05, (5., 3.))
    h.worker = SimpleNamespace(poll=lambda: Result(req, False, False, 0., 0., .5,
        status=-1, message='worker timeout'))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    adapter.SafeMPC.on_result(h)
    assert h.recovery.active and h.supervisor.plan is None
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    assert any(event == 'worker_recovery_started' for event, _ in h.trace.events)


def test_submit_due_skips_doomed_prediction_window_without_burning_plan_id():
    h = Harness(1.08)
    submitted = []
    h.worker = SimpleNamespace(submit=submitted.append)
    h.goal = (1., 0.)
    h.last_request_stamp = 1.0
    h.avoidance_topics = ('/obstacle',)
    h.integration_digest = 'd'
    h._last_solve_elapsed = 0.03
    h.supervisor.set_state(State(1.07, 10.07, 0., 0., 0., .1))
    obs_old = {'id': 'a', 'valid': True, 'frame': 'world', 'stamp_basis': 'gazebo_world_update',
               'stamp': 1.001, 'valid_until': 1.201}
    h._obstacles_for_state = lambda *args: (obs_old,)
    before_id = h.supervisor.last_request
    # Remaining = 1.201 - 1.08 = 0.121 < 0.1 + 0.03 = 0.130 -> do not submit doomed solve.
    adapter.SafeMPC._submit_due(h, 1.08, 10.08, True, True)
    assert submitted == [] and not h.request_in_flight and h.supervisor.last_request == before_id
    # Fresh prediction arrives -> immediately eligible to submit.
    obs_new = {**obs_old, 'stamp': 1.06, 'valid_until': 1.301}
    h._obstacles_for_state = lambda *args: (obs_new,)
    adapter.SafeMPC._submit_due(h, 1.08, 10.08, True, True)
    assert len(submitted) == 1 and h.request_in_flight


def test_submit_due_skips_same_deadline_until_new_prediction():
    h = Harness(1.08)
    submitted = []
    h.worker = SimpleNamespace(submit=submitted.append)
    h.goal = (1., 0.)
    h.last_request_stamp = 1.0
    h.avoidance_topics = ('/obstacle',)
    h.integration_digest = 'd'
    h._last_solve_elapsed = 0.
    h.supervisor.plan_steps = 3
    h.supervisor.set_state(State(1.07, 10.07, 0., 0., 0., .1))
    h.supervisor.plan = replace(h.supervisor.plan, request=replace(h.supervisor.plan.request,
                                 prediction_deadline=1.201))
    obs = {'id': 'a', 'valid': True, 'frame': 'world', 'stamp_basis': 'gazebo_world_update',
           'stamp': 1.001, 'valid_until': 1.201}
    h._obstacles_for_state = lambda *args: (obs,)
    before = h.supervisor.last_request
    adapter.SafeMPC._submit_due(h, 1.08, 10.08, True, True)
    assert not submitted and h.supervisor.last_request == before
    h._obstacles_for_state = lambda *args: ({**obs, 'stamp': 1.06, 'valid_until': 1.301},)
    adapter.SafeMPC._submit_due(h, 1.08, 10.08, True, True)
    assert len(submitted) == 1


def test_prediction_expiry_guard_with_live_inflight_replacement_stops_without_1s_lock(monkeypatch):
    h = Harness(1.201)
    h.supervisor.plan_steps = 3
    h.supervisor.expiry_margin = 0.
    old = h.supervisor.plan
    h.supervisor.plan = replace(old, request=replace(old.request, prediction_deadline=1.2),
                                controls=((old.a, old.omega),) * 3)
    h.supervisor.set_state(State(1.2, 10.2, 0., 0., 0., .1))
    h.avoidance_topics = ('/obstacle',)
    h.r3_obstacles = {'/obstacle': ({'id': 'a', 'valid': True, 'valid_until': 1.35}, 10.18)}
    h.request_in_flight = True
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.201)
    adapter.SafeMPC.on_result(h)
    assert h.supervisor.plan is None and not h.recovery.active
    assert h.lease_publisher.sent[-1][7:9] == [0., 0.]
    # When predictions actually expired, recovery lock triggers.
    h2 = Harness(1.201)
    h2.supervisor.plan_steps = 3
    h2.supervisor.expiry_margin = 0.
    old2 = h2.supervisor.plan
    h2.supervisor.plan = replace(old2, request=replace(old2.request, prediction_deadline=1.2),
                                 controls=((old2.a, old2.omega),) * 3)
    h2.supervisor.set_state(State(1.2, 10.2, 0., 0., 0., .1))
    h2.avoidance_topics = ('/obstacle',)
    h2.r3_obstacles = {'/obstacle': ({'id': 'a', 'valid': True, 'valid_until': 1.2}, 10.18)}
    h2.request_in_flight = True
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.201)
    adapter.SafeMPC.on_result(h2)
    assert h2.supervisor.plan is None and h2.recovery.active
    # If watchdog already expired on an earlier tick while replacement arrives now,
    # stale reason must not lock recovery once the replacement completes.
    h3 = Harness(1.201)
    h3.supervisor.plan = None
    h3.supervisor.reason = 'prediction expiry guard'
    h3.supervisor.set_state(State(1.2, 10.2, 0., 0., 0., .1))
    h3.avoidance_topics = ('/obstacle',)
    h3.r3_obstacles = {'/obstacle': ({'id': 'a', 'valid': True, 'valid_until': 1.35}, 10.18)}
    req3 = replace(h3.supervisor.request(1.2, 10.2, (5., 3.)), prediction_deadline=1.35)
    h3.worker = SimpleNamespace(poll=lambda: Result(req3, True, True, .2, 0., .02, controls=((.2, 0.),) * 3))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.201)
    adapter.SafeMPC.on_result(h3)
    assert not h3.recovery.active and h3.supervisor.plan.request.plan_id == req3.plan_id


def test_short_prediction_handoff_integrates_acceleration_across_deferred_ticks(monkeypatch):
    h = Harness(1.08)
    h.supervisor = Supervisor(dt=0.1, speed=(0., 0.5), acceleration=(-1., 1.), yaw_rate=(-1.5, 1.5),
                              state_age=0.2, expiry_margin=0., command_step=0.05, plan_steps=3)
    h.supervisor.observe_clock(1.08, 10.08)
    h.supervisor.set_state(State(1.07, 10.07, 0., 0., 0., 0.))
    h.supervisor.stop_command(1.07)
    h.stop_on_plan_switch = False
    # Remaining prediction window = 1.20 - 1.08 = 0.12 s (< 0.15 s), so the next 20 Hz tick will defer.
    req1 = replace(h.supervisor.request(1.07, 10.07, (4., 0.)), prediction_deadline=1.20)
    h.worker = SimpleNamespace(poll=lambda: Result(req1, True, True, 1.0, -1.5, .06,
                                                   controls=((1.0, -1.5),) * 3))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.08)
    adapter.SafeMPC.on_result(h)
    lease1 = h.lease_publisher.sent[-1]
    assert lease1[7] == pytest.approx(0.05) and lease1[8] == pytest.approx(-1.5)
    assert h.supervisor.previous == pytest.approx((1.0, -1.5))
    # Subsequent 20 Hz ticks are deferred while the active lease finishes.
    h.now = 1.12
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.12)
    adapter.SafeMPC.on_tick(h)
    assert any(event == 'lease_refresh_deferred' for event, _ in h.trace.events)
    # Next accepted plan arrives 0.11 s later with another short prediction window -> speed keeps ramping.
    h.now = 1.19
    h.supervisor.observe_clock(1.19, 10.19)
    h.supervisor.set_state(State(1.18, 10.18, 0., 0., 0., 0.05))
    req2 = replace(h.supervisor.request(1.18, 10.18, (4., 0.)), prediction_deadline=1.30)
    h.worker = SimpleNamespace(poll=lambda: Result(req2, True, True, 1.0, -1.5, .06,
                                                   controls=((1.0, -1.5),) * 3))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.19)
    adapter.SafeMPC.on_result(h)
    lease2 = h.lease_publisher.sent[-1]
    assert lease2[7] == pytest.approx(0.15) and lease2[8] == pytest.approx(-1.5)
    assert h.supervisor.previous == pytest.approx((1.0, -1.5))
    # If a non-deferred tick runs 0.01 s later on a longer plan, it advances only the uncovered 0.01 s.
    h.now = 1.20
    h.supervisor.plan = replace(h.supervisor.plan,
                                request=replace(h.supervisor.plan.request, prediction_deadline=1.40))
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.20)
    h.get_logger = lambda: SimpleNamespace(info=lambda message: None)
    h.last_reason = None
    adapter.SafeMPC.on_tick(h)
    lease3 = h.lease_publisher.sent[-1]
    assert lease3[7] == pytest.approx(0.16)
    assert h.supervisor.previous[0] == pytest.approx(1.0)

@pytest.mark.parametrize('safe', [True, False])
def test_lidar_result_rechecks_changed_static_geometry(monkeypatch, safe):
    from unittest.mock import Mock
    h=Harness(1.06)
    h.perception_mode='lidar_scene'
    h.supervisor.plan_steps=3
    h.supervisor.set_state(State(1.05,10.05,0.,0.,0.,.4))
    req=replace(h.supervisor.request(1.05,10.05,(5.,3.)),obstacles=(),
                static_obstacles=((1.,1.,.2),),prediction_deadline=1.35, speed_limit=h.supervisor.speed[1])
    result=Result(req,True,True,.3,.1,.01,controls=((.3,.1),)*3)
    h.worker=SimpleNamespace(poll=lambda:result)
    h._scene_for_state=lambda *args:((),((1.002,1.,.2),),1.35,True)
    h.stop_on_plan_switch=False
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.06)
    monkeypatch.setattr(adapter.SafeMPC,'_lidar_stream_healthy',lambda *args:True)
    check=Mock(return_value=safe)
    monkeypatch.setattr(adapter.SafeMPC,'_static_plan_safe',check)
    adapter.SafeMPC.on_result(h)
    check.assert_called_once()
    assert any(event=='scene_changed_stop' for event,_ in h.trace.events) is (not safe)
    if not safe:
        assert h.publisher.sent[-1] == (0.,0.)
        assert h.supervisor.plan is None


def test_submit_reserves_observed_solve_time_above_fifty_ms():
    h = Harness(1.08)
    submitted=[]
    h.worker=SimpleNamespace(submit=submitted.append)
    h.goal=(1.,0.);h.last_request_stamp=1.
    h.avoidance_topics=('/obstacle',);h.integration_digest='d'
    h._last_solve_elapsed=.12
    h.supervisor.solve_budget=.15
    h.supervisor.set_state(State(1.07,10.07,0.,0.,0.,.1))
    old={'id':'a','valid':True,'frame':'world','stamp_basis':'gazebo_world_update',
         'stamp':1.001,'valid_until':1.28}
    h._obstacles_for_state=lambda *args:(old,)
    adapter.SafeMPC._submit_due(h,1.08,10.08,True,True)
    assert not submitted
    h._obstacles_for_state=lambda *args:({**old,'stamp':1.07,'valid_until':1.38},)
    adapter.SafeMPC._submit_due(h,1.08,10.08,True,True)
    assert len(submitted)==1
