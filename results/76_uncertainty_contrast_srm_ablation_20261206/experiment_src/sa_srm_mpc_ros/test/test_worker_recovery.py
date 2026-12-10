from sa_srm_mpc_ros.core import WorkerRecovery


def event(seq, t, zero=True):
    return {'event_seq':seq, 'steady':t, 'event':'wheel_apply', 'wheel_enabled':not zero,
            'zero_joint_targets_issued':zero, 'zero_joint_targets_accepted':zero}


def test_requires_one_second_of_fresh_zero_feedback_and_low_speed():
    hold=WorkerRecovery(); hold.trigger()
    for i in range(101):
        t=10+i*.01; hold.observe(event(i+1,t),t)
        assert hold.ready(t,True,.01) == (i==100)
    hold.release(); assert not hold.active


def test_feedback_loss_speed_and_repeated_failure_restart_hold():
    hold=WorkerRecovery(); hold.trigger();hold.observe(event(1,1.),1.)
    assert not hold.ready(1.,True,0.)
    assert not hold.ready(1.11,True,0.)
    hold.observe(event(3,1.12),1.12) # missing sequence invalidates the feedback
    assert not hold.ready(1.12,True,0.)
    hold.observe(event(4,1.13),1.13)
    assert not hold.ready(1.13,True,.2)
    assert not hold.ready(1.14,False,0.)
    hold.trigger()
    assert not hold.ready(3.,True,0.)


def test_reject_queued_or_nonzero_drive_events():
    hold=WorkerRecovery();hold.trigger()
    hold.observe(event(1,1.),1.2)
    assert not hold.ready(1.2,True,0.)
    hold.observe(event(2,1.21,False),1.21)
    assert not hold.ready(1.21,True,0.)
