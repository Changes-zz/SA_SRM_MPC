import importlib.util
import json
from pathlib import Path
import threading
import time

import pytest

pytest.importorskip('rclpy')
spec = importlib.util.spec_from_file_location('r1_experiment', Path(__file__).with_name('r1_experiment.py'))
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_trace_batches_are_bounded_and_resume(tmp_path):
    path = tmp_path / 'trace'
    path.write_text(''.join(json.dumps({'n': i}) + '\n' for i in range(100)))
    offset, records = module.read_trace_batch(path, 0, limit=32)
    assert [r['n'] for r in records] == list(range(32))
    offset, records = module.read_trace_batch(path, offset, limit=32)
    assert [r['n'] for r in records] == list(range(32, 64))
    assert offset < path.stat().st_size


def test_partial_record_is_not_lost(tmp_path):
    path = tmp_path / 'trace'
    path.write_text('{"n": 1}\n{"n":')
    offset, records = module.read_trace_batch(path, 0)
    assert records == [{'n': 1}]
    with path.open('a') as stream:
        stream.write(' 2}\n')
    _, records = module.read_trace_batch(path, offset)
    assert records == [{'n': 2}]


def test_blocked_trace_io_does_not_block_observer_and_goal_is_detected(tmp_path):
    entered = threading.Event()
    release = threading.Event()
    def stalled_reader(path, offset):
        entered.set()
        assert release.wait(2.)
        return offset + 1, [{'event': 'goal_reached'}]
    reader = module.TraceReader(tmp_path/'trace', reader=stalled_reader)
    try:
        assert entered.wait(1.)
        assert not reader.goal.is_set()
        release.set()
        assert reader.goal.wait(1.)
        assert reader.max_wall >= reader.max_cpu
    finally:
        release.set()
        reader.close()


def test_reader_failure_is_visible(tmp_path):
    def broken(path, offset):
        raise OSError('disk failure')
    reader = module.TraceReader(tmp_path/'trace', reader=broken)
    try:
        deadline = time.monotonic()+1.
        while reader.error is None and time.monotonic()<deadline:
            time.sleep(.001)
        assert 'disk failure' in reader.error
    finally:
        reader.close()


def test_startup_requires_all_sources_after_first_command_without_relaxing_limits():
    ready = module.startup_ready
    assert not ready(2., None, 1.9, 1.9, 1.9, 1.9, 1.1, 1., 1.1, 1.)
    assert not ready(2., 1.95, 1.96, 1.94, 1.98, 1.98, 1.1, 1., 1.1, 1.)
    assert ready(2., 1.90, 1.96, 1.95, 1.98, 1.98, 1.1, 1., 1.1, 1.)
    assert not ready(2., 1.6, 1.96, 1.95, 1.98, 1.70, 1.1, 1., 1.1, 1.)
    assert not ready(2., 1.9, 1.96, 1.95, 1.98, 1.98, 1., 1., 1.1, 1.)
    assert not ready(2., 1.9, 1.96, 1.95, 1.98, 1.89, 1.1, 1., 1.1, 1.)


def test_nonzero_command_before_startup_ready_is_rejected():
    from types import SimpleNamespace
    guard = SimpleNamespace(commands=[], clock=1., first_command_at=None, first_clock_sim=None, first_odom_stamp=None, odom=[], ready_at=None,
                            current_lease=None, issue=None, args=SimpleNamespace(speed_limit=.2))
    msg = SimpleNamespace(data=[1.,0.,1.,1.,1.,1.,1.1,.1,0.,1.,2.])
    module.Guard.on_command(guard, msg)
    assert guard.issue == 'nonzero command before startup ready'
