from sa_srm_mpc_ros.experiment_process import BoundaryAudit


def event(seq=1, **overrides):
    base = dict(event_seq=seq, steady=10.0 + seq / 100, sim=1.05,
                event='wheel_apply', gate_active=True, wheel_enabled=True,
                state_stamp=1., expires=1.1, zero_joint_targets_issued=False,
                zero_joint_targets_accepted=None)
    return {**base, **overrides}


def test_stream_audit_uses_boundary_time_and_rejects_missing_events():
    audit = BoundaryAudit()
    assert audit.observe(event()) is None
    assert audit.observe(event(3)) == 'missing or reordered boundary event'


def test_expired_or_unleased_wheel_target_is_rejected():
    for data in (event(sim=1.1), event(expires=1.2), event(gate_active=False)):
        assert BoundaryAudit().observe(data) == 'invalid or expired wheel target'


def test_expiry_requires_execution_boundary_zero_acceptance():
    data = event(event='boundary_transition', reason='expired', wheel_enabled=False,
                 gate_active=False, zero_joint_targets_issued=True, zero_joint_targets_accepted=True)
    assert BoundaryAudit().observe(data) is None
    data['zero_joint_targets_accepted'] = False
    assert BoundaryAudit().observe(data) == 'zero joint target rejected'


def test_backward_steady_and_nonfinite_event_are_rejected():
    audit = BoundaryAudit()
    assert audit.observe(event()) is None
    assert audit.observe(event(2, steady=9.)) == 'boundary steady clock moved backward'
    assert BoundaryAudit().observe(event(sim=float('nan'))) == 'invalid boundary event'


def test_missing_boundary_observations_fail_closed():
    audit = BoundaryAudit()
    assert audit.check_timeout(10.) == 'boundary observation timeout'
    assert audit.observe(event()) is None
    assert audit.check_timeout(10.1) is None
    assert audit.check_timeout(10.3) == 'boundary observation timeout'
