import numpy as np
import pytest
from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking


def test_variable_interval_and_missing_observation():
    tracker = ObstacleTracking(measurement_std=.01)
    for t in [1., 1.1, 1.32, 1.42, 1.72, 2., 2.2, 2.4, 2.6, 2.8, 3.]:
        result = tracker.step(t, [t, 0.])
    mean = result[0]
    assert mean[2] == pytest.approx(1., abs=.03)
    missing = tracker.step(3.3, None)
    assert missing[0][0] == pytest.approx(mean[0] + .3 * mean[2])
    assert missing[2]['mean_states'][0, 0] == pytest.approx(missing[0][0] + .1 * missing[0][2])
    assert tracker.step(3.3, [1., 0.]) is None
    assert tracker.step(3.2, [1., 0.]) is None
    reacquired = tracker.step(10., [1., 0.])
    assert reacquired[0][2] == 0.
    assert reacquired[0][0] == pytest.approx(1., abs=.01)


def test_initial_loss_and_invalid_observation():
    tracker = ObstacleTracking()
    assert tracker.step(1., None) is None
    with pytest.raises(ValueError):
        tracker.step(1., [float('nan'), 0.])
    assert tracker.stamp is None


def test_prediction_validity_expires_and_distinguishes_coasting():
    from sa_srm_mpc_ros.obstacle_tracking import prediction_validity
    assert prediction_validity(1.,None,False,.3,.2) == (False,'uninitialized',1.)
    valid,mode,end=prediction_validity(1.,1.,True,.3,.2)
    assert valid and mode=='observed' and end==pytest.approx(1.2)
    valid,mode,end=prediction_validity(1.2,1.,True,.3,.2)
    assert valid and mode=='coasting' and end==pytest.approx(1.3)
    assert not prediction_validity(1.301,1.,True,.3,.2)[0]
    assert not prediction_validity(.9,1.,True,.3,.2)[0]


def test_irregular_observations_match_stage2_and_fixed_horizon_time():
    from prediction.obstacle_predictor import ObstaclePredictor
    from prediction.kalman_filter import transition_matrix, acceleration_process_covariance
    tracker=ObstacleTracking(dt=.1, measurement_std=.15, acceleration_std=.05, horizon=20)
    reference=ObstaclePredictor([0.,0.,0.,0.],np.diag([4.,4.,1.,1.]),
        acceleration_process_covariance(.1,.05), np.eye(2)*.15**2, .1, 20)
    last=None
    for stamp,observation in [(1.,[0.,.1]), (1.08,[.1,.2]), (1.23,[.2,.1]), (1.34,[.25,.15])]:
        if last is not None:
            reference.filter.A=transition_matrix(stamp-last)
            reference.filter.Q=acceleration_process_covariance(stamp-last,.05)
        reference.update(observation)
        mean,cov,forecast=tracker.step(stamp,observation)
        np.testing.assert_allclose(mean,reference.filter.mean,atol=1e-12)
        np.testing.assert_allclose(cov,reference.filter.cov,atol=1e-12)
        horizon=np.arange(1,21)[:,None]*.1
        np.testing.assert_allclose(forecast['mean_positions'],mean[:2]+horizon*mean[2:],atol=1e-12)
        np.testing.assert_allclose(tracker.predictor.filter.mean,mean,atol=0.)
        last=stamp
