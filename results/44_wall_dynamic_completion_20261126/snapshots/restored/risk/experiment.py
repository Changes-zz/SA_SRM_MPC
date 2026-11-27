"""Standalone deterministic Stage 3 acceptance data, separate from MPC."""
from dataclasses import dataclass
from pathlib import Path
import hashlib
import json
import platform
import numpy as np
import yaml
from ._validation import count, covariance_stack, finite_array, scalar
from .random_loss import random_loss, loss_components
from .adaptive_theta import adaptive_theta
from .spectral_risk import spectral_function, spectral_weights, spectral_risk
from .monte_carlo import sample_obstacle_states, prepare_risk_context, evaluate_candidate


def load_config(path=None):
    path = Path(path) if path else Path(__file__).resolve().parents[1] / "risk_config.yaml"
    with path.open(encoding="utf-8") as stream:
        cfg = yaml.safe_load(stream)
    for name in ("horizon", "sample_count"):
        count(cfg["model"][name], name)
    scalar(cfg["model"]["dt"], "dt", True)
    adaptive_theta([0], **cfg["adaptive"])
    random_loss([0, 0], [0, 0], [[1, 0]], [[0, 0]], **cfg["loss"])
    exp = cfg["experiment"]
    for name in ("theta_points", "quantile_points", "curve_points", "range_samples", "covariance_check_samples"):
        if count(exp[name], name) < 2:
            raise ValueError(f"{name} must be >=2")
    if isinstance(exp["seed"], bool) or not isinstance(exp["seed"], int) or exp["seed"] < 0:
        raise ValueError("seed must be a nonnegative integer")
    if finite_array(exp["joint_mean"], "joint_mean").shape != (4,):
        raise ValueError("joint_mean must have shape (4,)")
    covariance_stack([exp["joint_covariance"]], 4, "joint_covariance")
    means = finite_array(exp["obstacle_initial_means"], "obstacle_initial_means")
    if means.ndim != 2 or means.shape[1] != 4 or not len(means):
        raise ValueError("obstacle_initial_means must be nonempty (No,4)")
    for name in ("distance_range", "closing_speed_range", "range_position_bounds", "range_velocity_bounds"):
        bounds = finite_array(exp[name], name)
        if bounds.shape != (2,) or bounds[0] >= bounds[1]:
            raise ValueError(f"invalid {name}")
    if exp["distance_range"][0] <= 0 or exp["closing_speed_range"][0] < 0:
        raise ValueError("distance must be positive and closing speeds nonnegative")
    for name in ("curve_robot_position", "curve_robot_velocity"):
        if finite_array(exp[name], name).shape != (2,):
            raise ValueError(f"{name} must be (2,)")
    scalar(exp["closing_curve_center_distance"], "closing_curve_center_distance", True)
    for theta in exp["plot_thetas"]:
        scalar(theta, "plot theta")
    losses = finite_array(exp["fixture_losses"], "fixture_losses")
    if losses.ndim != 1 or not len(losses):
        raise ValueError("fixture_losses must be a nonempty vector")
    if not exp["candidates"]:
        raise ValueError("at least one candidate required")
    for candidate in exp["candidates"].values():
        for name in ("initial_position", "velocity"):
            if finite_array(candidate[name], name).shape != (2,):
                raise ValueError(f"candidate {name} must have shape (2,)")
    for name, value in cfg["validation"].items():
        scalar(value, name, True)
    count(cfg["visualization"]["dpi"], "dpi")
    if not 1 <= count(cfg["visualization"]["candidate_snapshot_step"], "snapshot step") <= cfg["model"]["horizon"]:
        raise ValueError("snapshot step exceeds horizon")
    return cfg


@dataclass
class RiskRun:
    arrays: dict
    summary: dict


def run_experiment(cfg):
    exp, params = cfg["experiment"], cfg["loss"]
    rng = np.random.default_rng(exp["seed"])
    m, n, dt = (cfg["model"][key] for key in ("sample_count", "horizon", "dt"))
    # A/B/C: one-dimensional controlled changes; geometry and closing stay separate.
    distances = np.linspace(*exp["distance_range"], exp["curve_points"])
    robot_p, robot_v = np.array(exp["curve_robot_position"]), np.array(exp["curve_robot_velocity"])
    obstacle_p = robot_p + np.column_stack([distances, np.zeros_like(distances)])
    distance_data = loss_components(robot_p, robot_v, obstacle_p, np.zeros_like(obstacle_p), **params)
    speeds = np.linspace(*exp["closing_speed_range"], exp["curve_points"])
    speed_positions = np.tile(robot_p + [exp["closing_curve_center_distance"], 0], (len(speeds), 1))
    speed_velocities = np.column_stack([-speeds, np.zeros_like(speeds)])
    speed_data = loss_components(robot_p, [0, 0], speed_positions, speed_velocities, **params)
    receding = loss_components(robot_p, [-1, 0], speed_positions, np.zeros_like(speed_positions), **params)
    range_positions = rng.uniform(*exp["range_position_bounds"], (exp["range_samples"], 2))
    range_velocities = rng.uniform(*exp["range_velocity_bounds"], (exp["range_samples"], 2))
    range_losses = random_loss(robot_p, robot_v, range_positions, range_velocities, **params)
    theta_grid = np.linspace(0, cfg["adaptive"]["theta_max"], exp["theta_points"])
    fixture_losses = np.array(exp["fixture_losses"])
    fixture_weights = np.array([spectral_weights(t, len(fixture_losses)) for t in theta_grid])
    fixture_risks = np.array([spectral_risk(fixture_losses, w) for w in fixture_weights])
    quantiles = np.linspace(0, 1, exp["quantile_points"])
    phi = np.array([spectral_function(t, quantiles) for t in exp["plot_thetas"]])
    plot_weights = np.array([spectral_weights(t, m) for t in exp["plot_thetas"]])
    sigma_grid = np.linspace(0, 1.5*cfg["adaptive"]["sigma_ref"], exp["curve_points"])
    adaptation_grid = adaptive_theta(sigma_grid, **cfg["adaptive"])
    # Controlled joint-covariance experiment, with signed p-v correlations.
    joint_prediction = {"mean_states": np.array([exp["joint_mean"]]), "cov_states": np.array([exp["joint_covariance"]])}
    joint_samples = sample_obstacle_states(joint_prediction, exp["covariance_check_samples"], rng)[0]
    joint_mean, joint_cov = joint_samples.mean(axis=0), np.cov(joint_samples.T)
    # Synthetic CV Gaussian marginals; no filter or MPC is run here.
    times = np.arange(1, n+1)*dt
    predictions = []
    p0 = np.array(exp["joint_covariance"])
    for initial in np.array(exp["obstacle_initial_means"]):
        means, covs = [], []
        for t in times:
            a = np.eye(4)
            a[:2, 2:] = np.eye(2)*t
            means.append(a @ initial)
            covs.append(a @ p0 @ a.T)
        predictions.append({"mean_states": np.array(means), "cov_states": np.array(covs)})
    context = prepare_risk_context(predictions, m, rng, **cfg["adaptive"])
    random_state = repr(rng.bit_generator.state)
    candidate_positions, candidate_velocities, candidate_losses, candidate_risks, totals = [], [], [], [], []
    repeat_error = 0.
    for candidate in exp["candidates"].values():
        velocities = np.tile(candidate["velocity"], (n, 1))
        positions = np.array(candidate["initial_position"]) + times[:, None]*velocities
        first = evaluate_candidate(positions, velocities, context, params)
        second = evaluate_candidate(positions, velocities, context, params)
        repeat_error = max(repeat_error, float(np.max(np.abs(first["losses"]-second["losses"]))),
                           float(np.max(np.abs(first["risks"]-second["risks"]))))
        candidate_positions.append(positions)
        candidate_velocities.append(velocities)
        candidate_losses.append(first["losses"])
        candidate_risks.append(first["risks"])
        totals.append(first["total_risk"])
    weights = context.weights
    tolerance = cfg["validation"]["algebra_tolerance"]
    checks = {
        "A_distance_loss_decreases": bool(np.all(np.diff(distance_data["losses"]) <= tolerance)),
        "B_closing_loss_increases": bool(np.all(np.diff(speed_data["losses"]) >= -tolerance)),
        "C_receding_equals_proximity": bool(np.max(np.abs(receding["losses"]-receding["proximity"])) <= tolerance),
        "D_random_losses_bounded": bool(np.isfinite(range_losses).all() and range_losses.min() >= 0 and range_losses.max() <= 1+params["kappa"]),
        "theta_zero_equals_empirical_mean": bool(abs(fixture_risks[0]-fixture_losses.mean()) <= tolerance),
        "fixed_loss_risk_nondecreasing": bool(np.all(np.diff(fixture_risks) >= -tolerance)),
        "weights_nonnegative": bool(weights.min() >= 0),
        "weights_normalized": bool(np.max(np.abs(weights.sum(axis=-1)-1)) <= tolerance),
        "weights_nondecreasing": bool(np.all(np.diff(weights, axis=-1) >= -tolerance)),
        "constant_loss_invariant": all(abs(spectral_risk(np.full(m, .4), spectral_weights(t, m))-.4) <= tolerance for t in theta_grid),
        "risk_within_sample_bounds": bool(np.all(np.array(candidate_risks) >= np.min(candidate_losses, axis=-1)-tolerance)
                                               and np.all(np.array(candidate_risks) <= np.max(candidate_losses, axis=-1)+tolerance)),
        "joint_mean_recovered": bool(np.max(np.abs(joint_mean-exp["joint_mean"])) <= cfg["validation"]["joint_mean_atol"]),
        "joint_covariance_recovered": bool(np.max(np.abs(joint_cov-p0)) <= cfg["validation"]["joint_covariance_atol"]),
        "same_candidate_exact_repeat": repeat_error == 0,
        "evaluation_does_not_draw_randomness": random_state == repr(rng.bit_generator.state),
        "candidate_risks_differ": bool(np.ptp(totals) > tolerance) if len(totals) > 1 else True,
    }
    arrays = dict(distances=distances, distance_losses=distance_data["losses"], distance_proximity=distance_data["proximity"],
                  closing_speeds=speeds, closing_losses=speed_data["losses"], receding_losses=receding["losses"],
                  range_positions=range_positions, range_velocities=range_velocities, range_losses=range_losses,
                  theta_grid=theta_grid, fixture_losses=fixture_losses, fixture_weights=fixture_weights, fixture_risks=fixture_risks,
                  quantiles=quantiles, spectral_functions=phi, plot_weights=plot_weights,
                  sigma_grid=sigma_grid, adaptation_grid=adaptation_grid,
                  joint_samples=joint_samples, joint_empirical_mean=joint_mean, joint_empirical_covariance=joint_cov,
                  times=times, mean_states=context.mean_states, cov_states=context.cov_states,
                  obstacle_samples=context.samples, sigma=context.sigma, theta=context.theta, weights=context.weights,
                  candidate_positions=np.array(candidate_positions), candidate_velocities=np.array(candidate_velocities),
                  candidate_losses=np.array(candidate_losses), candidate_risks=np.array(candidate_risks))
    summary = {"stage": 3, "passed": all(checks.values()), "checks": checks,
               "fixture_risk_theta_zero": float(fixture_risks[0]), "fixture_risk_theta_max": float(fixture_risks[-1]),
               "random_loss_min": float(range_losses.min()), "random_loss_max": float(range_losses.max()),
               "loss_upper_bound": 1+params["kappa"], "weight_sum_max_error": float(np.max(np.abs(weights.sum(axis=-1)-1))),
               "joint_mean_max_error": float(np.max(np.abs(joint_mean-exp["joint_mean"]))),
               "joint_covariance_max_error": float(np.max(np.abs(joint_cov-p0))),
               "repeat_max_error": repeat_error, "candidate_total_risks": dict(zip(exp["candidates"], totals)),
               "sigma_range": [float(context.sigma.min()), float(context.sigma.max())],
               "theta_range": [float(context.theta.min()), float(context.theta.max())]}
    return RiskRun(arrays, summary)


def save_run(run, config, output_dir):
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(directory / "risk_data.npz", **run.arrays)
    for filename, data in (("summary.json", run.summary), ("config_snapshot.json", config)):
        (directory / filename).write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    np.savetxt(directory / "fixture_risk.csv", np.column_stack([run.arrays["theta_grid"], run.arrays["fixture_risks"]]),
               delimiter=",", header="theta,spectral_risk", comments="")
    root = Path(__file__).resolve().parents[1]
    sources = [root / "risk_main.py", root / "risk_config.yaml", *root.glob("risk/*.py"),
               root / "visualization/risk_plots.py", *root.glob("tests/test_*risk*.py"),
               root / "tests/test_random_loss.py", root / "tests/test_adaptive_theta.py",
               root / "tests/test_spectral_weights.py", root / "tests/test_monte_carlo.py"]
    provenance = {"python": platform.python_version(), "numpy": np.__version__, "seed": config["experiment"]["seed"],
                  "sources_sha256": {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                                     for p in sorted(set(sources)) if p.exists()}}
    (directory / "provenance.json").write_text(json.dumps(provenance, indent=2), encoding="utf-8")
