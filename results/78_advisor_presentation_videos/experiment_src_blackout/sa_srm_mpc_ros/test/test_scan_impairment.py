from types import SimpleNamespace as N
import math
from sa_srm_mpc_ros.scan_impairment import ScanImpairment


def test_noise_preserves_stamp_invalid_returns_and_reproducibility():
    msg = N(header=N(stamp=123), range_min=.1, range_max=10., ranges=[2.]*100+[float('inf'),float('nan'),0.])
    a, b = ScanImpairment(.01,.05,7), ScanImpairment(.01,.05,7)
    for ch in (a,b): ch.receive(msg,1.)
    assert not list(a.ready(1.049))
    x, y = list(a.ready(1.05))[0], list(b.ready(1.05))[0]
    assert x.header.stamp == msg.header.stamp
    assert x.ranges[:100] == y.ranges[:100] and x.ranges[:100] != msg.ranges[:100]
    assert all(v==2. for v in msg.ranges[:100])
    assert x.ranges[-3] == float('inf') and math.isnan(x.ranges[-2]) and x.ranges[-1] == 0.


def test_delay_queue_is_bounded_and_explicitly_counts_drops():
    ch = ScanImpairment(delay=.05, capacity=2)
    for i in range(3): ch.receive(N(header=N(stamp=i),range_min=.1,range_max=10.,ranges=[1.]),float(i))
    assert ch.dropped == 1
    assert [x.header.stamp for x in ch.ready(5.)] == [1,2]
