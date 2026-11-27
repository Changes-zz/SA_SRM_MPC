from collections import deque
from types import SimpleNamespace as N
from unittest.mock import Mock
import pytest
pytest.importorskip('rclpy')
pytest.importorskip('obstacle_detector.msg')
from builtin_interfaces.msg import Time as Stamp
from tf2_ros import TransformException
from sa_srm_mpc_ros.lidar_obstacle_bridge import LidarObstacleBridge as Bridge


def fake(now=10.):
    f=N(fixed_frame='world',pending=deque(),last_ros=now,last_receipt=100.,max_age=.3,stream_fault=False,
        counts={'queue_overflow':0,'tf_timeout':0,'clock_reset':0},scans={},tracks=N(reset=Mock()),classifier=N(reset=Mock()),
        invalid=Mock(),get_clock=lambda:N(now=lambda:N(nanoseconds=int(now*1e9))))
    return f


def test_scan_loss_publishes_invalid_once(monkeypatch):
    f=fake(); monkeypatch.setattr('sa_srm_mpc_ros.lidar_obstacle_bridge.time.monotonic',lambda:100.31)
    Bridge.process_pending(f); Bridge.process_pending(f)
    f.invalid.assert_called_once_with(10.,'source_timeout')


def test_missing_tf_times_out(monkeypatch):
    f=fake(); f.pending.append((N(header=N(stamp=Stamp(sec=10),frame_id='laser')),100.))
    f.buffer=N(lookup_transform=Mock(side_effect=TransformException('missing')))
    monkeypatch.setattr('sa_srm_mpc_ros.lidar_obstacle_bridge.time.monotonic',lambda:100.1)
    Bridge.process_pending(f); f.invalid.assert_not_called()
    monkeypatch.setattr('sa_srm_mpc_ros.lidar_obstacle_bridge.time.monotonic',lambda:100.31)
    Bridge.process_pending(f)
    assert f.counts['tf_timeout']==1 and f.invalid.call_count==1


def test_clock_reversal_clears_state():
    f=fake(9.); f.last_ros=10.; f.pending.append(('old',100.)); f.scans={1:'old'}
    Bridge.process_pending(f)
    assert not f.pending and not f.scans
    f.tracks.reset.assert_called_once(); f.invalid.assert_called_once_with(9.,'clock_reset')


def test_queue_overflow_marks_invalid(monkeypatch):
    f=fake(); f.pending=deque([(object(),100.) for _ in range(10)])
    monkeypatch.setattr('sa_srm_mpc_ros.lidar_obstacle_bridge.time.monotonic',lambda:101.)
    Bridge.on_obstacles(f,object())
    assert len(f.pending)==10 and f.counts['queue_overflow']==1
    f.invalid.assert_called_once_with(10.,'queue_overflow')


def test_fault_message_is_fail_closed():
    import json
    f=N(fixed_frame='world',counts={'queue_overflow':0,'tf_timeout':0,'clock_reset':0},publisher=N(publish=Mock()))
    Bridge.invalid(f,10.,'source_timeout')
    payload=json.loads(f.publisher.publish.call_args.args[0].data)
    assert payload['valid'] is False and payload['visibility_complete'] is False
    assert payload['reason']=='source_timeout' and payload['valid_until']==10.
