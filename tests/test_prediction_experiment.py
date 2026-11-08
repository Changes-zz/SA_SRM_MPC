from copy import deepcopy
import json
import numpy as np
import pytest
from prediction.experiment import run_experiment, save_run
from prediction.settings import PredictionConfig


def test_default_position_and_velocity_estimation_meet_trial_thresholds():
    run = run_experiment(PredictionConfig.load())
    assert run.summary["passed"]
    assert run.summary["estimated_position_rmse"] < .8 * run.summary["measurement_position_rmse"]
    assert run.summary["estimated_velocity_rmse"] < .1
    assert run.summary["numerics"]["position_variance_nondecreasing"]


def test_experiment_repeatability_and_saved_full_joint_arrays(tmp_path):
    cfg = PredictionConfig.load()
    a, b = run_experiment(cfg), run_experiment(cfg)
    np.testing.assert_array_equal(a.measurements, b.measurements)
    np.testing.assert_array_equal(a.estimates, b.estimates)
    for key in a.predictions:
        np.testing.assert_array_equal(a.predictions[key], b.predictions[key])
    save_run(a, cfg, tmp_path)
    with np.load(tmp_path / "prediction_data.npz") as stored:
        assert stored["measurements"].shape == (201, 2)
        assert stored["cov_states"].shape == (201, 20, 4, 4)
        np.testing.assert_array_equal(stored["cov_states"], a.predictions["cov_states"])
    assert json.loads((tmp_path / "summary.json").read_text())["passed"]
    assert len((tmp_path / "observations.csv").read_text().splitlines()) == 202


@pytest.mark.parametrize("measurement_std", [.05, .15, .5])
@pytest.mark.parametrize("acceleration_std", [0., .05, .5])
def test_noise_settings(measurement_std, acceleration_std):
    cfg = deepcopy(PredictionConfig.load())
    cfg.filter.update(measurement_std=measurement_std, acceleration_std=acceleration_std)
    run = run_experiment(cfg)
    assert run.summary["passed"], run.summary
    assert run.summary["numerics"]["position_variance_nondecreasing"]


def test_measurement_noise_scales_observation_error_and_posterior_covariance():
    low, high = PredictionConfig.load(), PredictionConfig.load()
    low.filter["measurement_std"], high.filter["measurement_std"] = .05, .5
    a, b = run_experiment(low), run_experiment(high)
    np.testing.assert_allclose(b.measurements-b.truth[:, :2], 10*(a.measurements-a.truth[:, :2]), atol=1e-14)
    assert np.trace(b.covariances[-1, :2, :2]) > np.trace(a.covariances[-1, :2, :2])
    assert b.summary["estimated_position_rmse"] > a.summary["estimated_position_rmse"]


def test_larger_q_increases_forecast_uncertainty_for_same_initial_posterior():
    low, high = PredictionConfig.load(), PredictionConfig.load()
    low.filter["acceleration_std"], high.filter["acceleration_std"] = 0., .5
    a, b = low.make_predictor(), high.make_predictor()
    a.update([0, 0])
    b.update([0, 0])
    pa, pb = a.predict_horizon(), b.predict_horizon()
    for ca, cb in zip(pa["cov_states"], pb["cov_states"]):
        assert np.linalg.eigvalsh(cb-ca).min() >= -1e-12
    assert np.trace(pb["cov_positions"][-1]) > np.trace(pa["cov_positions"][-1])
