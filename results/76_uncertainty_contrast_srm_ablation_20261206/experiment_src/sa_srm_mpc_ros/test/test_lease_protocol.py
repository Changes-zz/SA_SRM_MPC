import pytest
from sa_srm_mpc_ros.lease_protocol import ShadowLeaseEncoder


def test_zero_is_atomic_ordered_and_never_a_retimestamped_plan():
    encoder = ShadowLeaseEncoder(session=123)
    first = encoder.zero(2, 4.0)
    second = encoder.zero(3, 5.0)
    assert first[:10] == [123., 2., 1., 0., 1., 4., 4., 0., 0., 4.]
    assert second[:10] == [123., 3., 1., 0., 2., 5., 5., 0., 0., 5.]
    assert 0 < first[10] <= second[10]


@pytest.mark.parametrize('session', [0, -1, 2**53])
def test_session_id_must_be_exactly_representable(session):
    with pytest.raises(ValueError):
        ShadowLeaseEncoder(session=session)


@pytest.mark.parametrize('epoch,now', [(-1, 1.), (0, float('nan')), (0, -1.)])
def test_bad_clocks_and_epochs_fail_closed(epoch, now):
    with pytest.raises(ValueError):
        ShadowLeaseEncoder(1).zero(epoch, now)
