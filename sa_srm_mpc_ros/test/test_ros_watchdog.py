"""Test node-level immediate zero publishing without starting ROS or a robot."""
from dataclasses import replace
from types import SimpleNamespace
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


def test_watchdog_publishes_zero_between_regular_ticks(monkeypatch):
    h=Harness(1.09);monkeypatch.setattr(adapter.time,'monotonic',lambda:10.09)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent==[(0.,0.)]
    assert h.supervisor.plan is None
    assert h.trace.events[1][0]=='watchdog_stop'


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
    old = h.supervisor.plan.request
    previously_sent_v = h.supervisor.sent_v
    previous_acceleration = h.supervisor.previous[0]
    previous_update_time = h.supervisor.sent_ros
    h.supervisor.set_state(State(1.05, 10.05, 0., 0., 0., .4))
    req=h.supervisor.request(1.05,10.05,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,True,True,.3,.1,.01))
    h.stop_on_plan_switch=False
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.06)
    adapter.SafeMPC.on_result(h)
    assert h.publisher.sent == [(0., 0.)]
    lease = h.lease_publisher.sent[-1]
    assert lease[3] == req.plan_id
    assert lease[5:7] == pytest.approx([1.05, 1.15])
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


def test_nonzero_lease_uses_original_stamp_and_twist_is_always_zero(monkeypatch):
    h = Harness(1.06)
    monkeypatch.setattr(adapter.time, 'monotonic', lambda: 10.06)
    plan = h.supervisor.plan
    v, omega, _ = h._publish_command(1.06, .1, .2, plan)
    lease = h.lease_publisher.sent[-1]
    assert (v, omega) == (.1, .2)
    assert lease[3] == plan.request.plan_id and lease[5] == 1.0 and lease[6] == 1.1
    assert lease[7:9] == [.1, .2]
    assert h.publisher.sent == [(0., 0.)]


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
    h.supervisor.expiry_margin=0.
    h.supervisor.set_state(State(1.08,10.08,0.,0.,0.,.4))
    req=h.supervisor.request(1.08,10.08,(5.,3.))
    h.worker=SimpleNamespace(poll=lambda:Result(req,True,True,.3,.1,.01))
    h.stop_on_plan_switch=False
    monkeypatch.setattr(adapter.time,'monotonic',lambda:10.101)
    adapter.SafeMPC.on_result(h)
    assert h.supervisor.plan.request.plan_id == req.plan_id
    assert not any(e=='watchdog_stop' for e,_ in h.trace.events)
    assert h.lease_publisher.sent[-1][5:7] == pytest.approx([1.08,1.18])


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
