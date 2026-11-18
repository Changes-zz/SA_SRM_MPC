from sa_srm_mpc_ros.experiment_process import LeaseAudit


def test_lease_audit_accepts_reordered_trace_then_catches_expired_command():
    a=LeaseAudit()
    a.command_received(.02,.1,10.)
    assert a.check(10.01,1.05) is None
    a.trace_received(dict(event='tick',v=.02,omega=.1,plan_id=3,expires=1.1,published_steady=9.999))
    assert a.check(10.02,1.09) is None
    assert a.check(10.03,1.1)=='nonzero command persisted past plan expiry'
    a.command_received(0.,0.,10.04)
    assert a.check(10.05,1.2) is None


def test_lease_audit_fails_closed_on_missing_trace_and_accepts_trace_first():
    a=LeaseAudit();a.command_received(.1,0.,5.)
    assert a.check(5.041,2.)=='nonzero command lacks matching plan lease'
    b=LeaseAudit()
    b.trace_received(dict(event='tick',v=.1,omega=0.,plan_id=1,expires=2.1,published_steady=5.))
    b.command_received(.1,0.,5.005)
    assert b.check(5.02,2.09) is None
    assert b.check(5.03,2.1)=='nonzero command persisted past plan expiry'
