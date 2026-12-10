"""Independent Stage 2 experiment. Ground truth is used only for offline scoring."""
from dataclasses import dataclass
from pathlib import Path
import csv
import hashlib
import json
import platform

import numpy as np

from environment.dynamic_obstacle import DynamicObstacle
from .kalman_filter import transition_matrix, measurement_matrix


@dataclass
class PredictionRun:
    times: np.ndarray
    truth: np.ndarray
    measurements: np.ndarray
    estimates: np.ndarray
    covariances: np.ndarray
    gains: np.ndarray
    innovations: np.ndarray
    innovation_covariances: np.ndarray
    predictions: dict
    summary: dict


def rmse(errors):
    """RMS Euclidean error, not RMS over individual scalar coordinates."""
    return float(np.sqrt(np.mean(np.sum(np.asarray(errors)**2, axis=-1))))


def verify_numerics(run, config):
    """Closed-form checks, independent of the recursive horizon implementation."""
    a, h, q, r = transition_matrix(config.model["dt"]), measurement_matrix(), config.q, config.r
    covariance_error, mean_error, state_error, update_error = 0., 0., 0., 0.
    prior_mean = np.asarray(config.filter["initial_mean"])
    prior_cov = np.diag(config.filter["initial_covariance_diagonal"])
    for k in range(len(run.times)):
        if k:
            prior_mean = a @ run.estimates[k-1]
            prior_cov = a @ run.covariances[k-1] @ a.T + q
        s = h @ prior_cov @ h.T + r
        gain = np.linalg.solve(s, (prior_cov @ h.T).T).T
        innovation = run.measurements[k] - h @ prior_mean
        expected_mean = prior_mean + gain @ innovation
        # Gaussian conditioning identity independent of Joseph-form implementation.
        expected_cov = prior_cov - gain @ h @ prior_cov
        state_error = max(state_error, float(np.max(np.abs(expected_mean - run.estimates[k]))),
                          float(np.max(np.abs(innovation - run.innovations[k]))),
                          float(np.max(np.abs(s - run.innovation_covariances[k]))),
                          float(np.max(np.abs(gain - run.gains[k]))))
        update_error = max(update_error, float(np.max(np.abs(expected_cov - run.covariances[k]))))
    for tau in range(1, config.model["horizon"] + 1):
        power = np.linalg.matrix_power(a, tau)
        noise = sum(np.linalg.matrix_power(a, i) @ q @ np.linalg.matrix_power(a, i).T for i in range(tau))
        expected_cov = power @ run.covariances @ power.T + noise
        expected_mean = run.estimates.copy()
        expected_mean[:, :2] += tau * config.model["dt"] * run.estimates[:, 2:]
        covariance_error = max(covariance_error, float(np.max(np.abs(expected_cov - run.predictions["cov_states"][:, tau-1]))))
        mean_error = max(mean_error, float(np.max(np.abs(expected_mean - run.predictions["mean_states"][:, tau-1]))))
    combined = np.concatenate([run.covariances, run.predictions["cov_states"].reshape(-1, 4, 4)])
    symmetry_error = float(np.max(np.abs(combined - combined.transpose(0, 2, 1))))
    minimum_eigenvalue = float(np.linalg.eigvalsh(combined).min())
    position_variances = np.linalg.eigvalsh(run.predictions["cov_positions"])[..., -1]
    minimum_growth = float(np.diff(position_variances, axis=1).min()) if config.model["horizon"] > 1 else 0.
    tolerance = config.validation["algebra_tolerance"]
    covariance_tolerance = config.validation["covariance_tolerance"]
    passed = (max(covariance_error, mean_error, state_error, update_error) <= tolerance
              and symmetry_error <= covariance_tolerance and minimum_eigenvalue >= -covariance_tolerance)
    return {"passed": bool(passed), "max_horizon_covariance_error": covariance_error,
            "max_horizon_mean_error": mean_error, "max_filter_state_diagnostic_error": state_error,
            "max_filter_covariance_error": update_error, "max_covariance_asymmetry": symmetry_error,
            "minimum_covariance_eigenvalue": minimum_eigenvalue,
            "minimum_forecast_position_variance_increment": minimum_growth,
            "position_variance_nondecreasing": bool(minimum_growth >= -covariance_tolerance)}


def run_experiment(config):
    config.validate()
    dt, horizon = config.model["dt"], config.model["horizon"]
    count = config.simulation["sample_count"]
    obstacle = DynamicObstacle(config.simulation["true_initial_state"], dt)
    predictor = config.make_predictor()  # no access to true initial state/velocity
    rng = np.random.default_rng(config.simulation["seed"])
    truth, measurements, estimates, covariances, gains, innovations, innovation_covs = [], [], [], [], [], [], []
    predictions = {key: [] for key in ("mean_states", "cov_states", "mean_positions", "mean_velocities", "cov_positions")}
    for k in range(count):
        if k:
            obstacle.advance()
        observation = obstacle.observe(rng, config.r)
        # Only the 2-vector sensor observation enters the filter.
        mean, cov = predictor.update(observation)
        forecast = predictor.predict_horizon(horizon)
        truth.append(obstacle.state)
        measurements.append(observation)
        estimates.append(mean)
        covariances.append(cov)
        gains.append(predictor.filter.gain.copy())
        innovations.append(predictor.filter.innovation.copy())
        innovation_covs.append(predictor.filter.innovation_covariance.copy())
        for key, values in forecast.items():
            predictions[key].append(values)
    run = PredictionRun(np.arange(count)*dt, *[np.asarray(values) for values in
        (truth, measurements, estimates, covariances, gains, innovations, innovation_covs)],
        {key: np.asarray(values) for key, values in predictions.items()}, {})
    # Offline evaluation starts here, after all filter/prediction computations.
    burn = config.simulation["burn_in_samples"]
    measurement_error = run.measurements - run.truth[:, :2]
    position_error = run.estimates[:, :2] - run.truth[:, :2]
    velocity_error = run.estimates[:, 2:] - run.truth[:, 2:]
    true_future_positions = run.truth[:, None, :2] + np.arange(1, horizon+1)[None, :, None]*dt*run.truth[:, None, 2:]
    horizon_error = run.predictions["mean_positions"] - true_future_positions
    summary = {"stage": 2, "sample_count": count, "burn_in_samples": burn,
               "dt": dt, "horizon": horizon,
               "measurement_std": config.filter["measurement_std"],
               "filter_acceleration_std": config.filter["acceleration_std"],
               "truth_process_noise": "zero; strictly constant velocity",
               "measurement_position_rmse": rmse(measurement_error[burn:]),
               "estimated_position_rmse": rmse(position_error[burn:]),
               "estimated_velocity_rmse": rmse(velocity_error[burn:]),
               "full_run_position_rmse": rmse(position_error),
               "full_run_velocity_rmse": rmse(velocity_error),
               "last_step_horizon_position_rmse": rmse(horizon_error[burn:, -1]),
               "final_estimate": run.estimates[-1].tolist(),
               "final_true_state": run.truth[-1].tolist(),
               "numerics": verify_numerics(run, config)}
    summary["position_rmse_improved"] = summary["estimated_position_rmse"] < summary["measurement_position_rmse"]
    summary["passed"] = bool(summary["numerics"]["passed"] and summary["position_rmse_improved"]
                             and summary["estimated_velocity_rmse"] <= config.validation["velocity_rmse_limit"])
    run.summary = summary
    return run


def save_run(run, config, output_dir):
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(directory / "prediction_data.npz", times=run.times, truth=run.truth,
                        measurements=run.measurements, estimates=run.estimates, covariances=run.covariances,
                        gains=run.gains, innovations=run.innovations,
                        innovation_covariances=run.innovation_covariances, **run.predictions)
    np.savez_compressed(directory / "matrices.npz", A=transition_matrix(config.model["dt"]),
                        H=measurement_matrix(), Q=config.q, R=config.r,
                        initial_covariance=np.diag(config.filter["initial_covariance_diagonal"]))
    with (directory / "observations.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time", "measured_x", "measured_y"])
        writer.writerows(np.column_stack([run.times, run.measurements]))
    with (directory / "state_estimation.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time", "true_x", "true_y", "true_vx", "true_vy", "estimated_x", "estimated_y",
                         "estimated_vx", "estimated_vy", "measurement_position_error", "estimate_position_error", "estimate_velocity_error"])
        writer.writerows(np.column_stack([run.times, run.truth, run.estimates,
            np.linalg.norm(run.measurements-run.truth[:, :2], axis=1),
            np.linalg.norm(run.estimates[:, :2]-run.truth[:, :2], axis=1),
            np.linalg.norm(run.estimates[:, 2:]-run.truth[:, 2:], axis=1)]))
    for name, data in (("summary.json", run.summary), ("config_snapshot.json", config.as_dict())):
        (directory / name).write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    root = Path(__file__).resolve().parents[1]
    sources = [root / "prediction_main.py", root / "prediction_config.yaml", *root.glob("prediction/*.py"),
               root / "environment/dynamic_obstacle.py", root / "visualization/prediction_plots.py",
               *root.glob("tests/test_*predict*.py")]
    provenance = {"python": platform.python_version(), "numpy": np.__version__, "seed": config.simulation["seed"],
                  "sources_sha256": {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
                                     for path in sorted(sources) if path.exists()}}
    (directory / "provenance.json").write_text(json.dumps(provenance, indent=2), encoding="utf-8")
