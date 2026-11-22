from types import SimpleNamespace

import pytest
pytest.importorskip('rclpy')
from geometry_msgs.msg import PoseStamped

from sa_srm_mpc_ros.core import Result, State, Supervisor
from sa_srm_mpc_ros.node import SafeMPC


def test_goal_change_revokes_old_work_and_publishes_stop():
    supervisor = Supervisor()
    state = State(1., 1., 0., 0., 0., 0.)
    supervisor.set_state(state)
    request = supervisor.request(1., 1., (1., 0.))
    messages = []
    fake = SimpleNamespace(adapter=SimpleNamespace(frame='world'), supervisor=supervisor,
        goal=(1., 0.), goal_latched=True, last_request_stamp=1.,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
        _publish_command=lambda stamp: messages.append(stamp),
        trace=SimpleNamespace(emit=lambda *args, **kwargs: None),
        get_logger=lambda: SimpleNamespace(warning=lambda text: None))
    msg = PoseStamped()
    msg.header.frame_id = 'world'
    msg.pose.position.x, msg.pose.position.y = -2., -1.
    SafeMPC.on_goal(fake, msg)
    assert fake.goal == (-2., -1.)
    assert not fake.goal_latched and supervisor.goal_revision == 1
    assert messages == [1.]
    result = Result(request, True, True, 0., 0., .01)
    assert not supervisor.accept(result, 1.01, 1.01)
    assert 'epoch_or_goal_changed' in supervisor.reason


def test_goal_wrong_frame_is_ignored():
    fake = SimpleNamespace(adapter=SimpleNamespace(frame='world'), goal=(1., 0.),
                           get_logger=lambda: SimpleNamespace(warning=lambda text: None))
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    SafeMPC.on_goal(fake, msg)
    assert fake.goal == (1., 0.)
