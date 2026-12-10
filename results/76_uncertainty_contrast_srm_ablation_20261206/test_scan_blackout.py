"""Offline tests for the isolated validation relay; not a ROS smoke test."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as N
import math

import pytest

SOURCE = Path(__file__).parent/'experiment_src/sa_srm_mpc_ros/sa_srm_mpc_ros/scan_impairment.py'
spec = importlib.util.spec_from_file_location('exp76_scan_impairment', SOURCE)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def scan(stamp):
    return N(header=N(stamp=N(sec=stamp, nanosec=0)), range_min=.1, range_max=10.,
             angle_min=-math.pi, angle_increment=math.pi/4, ranges=[1.]*9)


def test_sector_and_time_and_recovery(monkeypatch):
    monkeypatch.setenv('SA_EXP76_BLACKOUT', '2,1,-60,60')
    ch = module.ScanImpairment(delay=.05)
    for t in [10, 12, 13]:
        ch.receive(scan(t), t)
    first, occluded, after = list(ch.ready(20))
    assert first.ranges == [1.]*9 and after.ranges == [1.]*9
    assert [i for i, v in enumerate(occluded.ranges) if math.isinf(v)] == [3, 4, 5]
    assert ch.masked_scans == 1


def test_opt_in_and_invalid_config(monkeypatch):
    monkeypatch.delenv('SA_EXP76_BLACKOUT', raising=False)
    ch = module.ScanImpairment()
    ch.receive(scan(10), 10)
    assert next(ch.ready(10)).ranges == [1.]*9
    monkeypatch.setenv('SA_EXP76_BLACKOUT', '2,0,-60,60')
    with pytest.raises(ValueError):
        module.ScanImpairment()


def test_two_distinct_pulses(monkeypatch):
    monkeypatch.setenv('SA_EXP76_BLACKOUT', '2,0.55,-60,60;4,0.55,-60,60')
    ch = module.ScanImpairment()
    for t in (10, 12, 13, 14, 15):
        ch.receive(scan(t), t)
    data = list(ch.ready(20))
    assert [any(math.isinf(r) for r in x.ranges) for x in data] == [False, True, False, True, False]
    assert ch.masked_scans == 2
