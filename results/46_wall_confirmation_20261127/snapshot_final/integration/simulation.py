"""Sensor -> KF -> frozen SRM inputs -> constrained MPC -> plant execution."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import platform
import numpy as np
import scipy
from environment.dynamic_obstacle import DynamicObstacle
from environment.robot import Robot
from environment.simulation import goal_reached, _json_safe
from prediction.obstacle_predictor import ObstaclePredictor
from prediction.kalman_filter import acceleration_process_covariance
from .solver import IntegratedSolver
from .settings import serializable_config


def segment_surface_gaps(robot_start, robot_end, obstacle_start, obstacle_end, combined_radius):
    """Offline closest approach of the two executed Euler/CV line segments."""
    r0 = np.asarray(robot_start)-np.asarray(obstacle_start)
    r1 = np.asarray(robot_end)-np.asarray(obstacle_end)
    delta = r1-r0
    squared = np.sum(delta**2, axis=-1)
    alpha = np.divide(-np.sum(r0*delta, axis=-1), squared, out=np.zeros_like(squared), where=squared > 0)
    alpha = np.clip(alpha, 0, 1)
    return np.linalg.norm(r0+alpha[..., None]*delta, axis=-1)-combined_radius


@dataclass
class IntegratedRun:
    arrays: dict
    records: list
    summary: dict


def run_simulation(config, scene):
    base = config["base"]
    dt, n = base.model["dt"], base.model["horizon"]
    robot = Robot(np.asarray(scene["initial_state"], float), dt)
    goal = np.asarray(scene["goal"], float)
    obstacles = [DynamicObstacle(state, dt) for state in scene["obstacles"]]
    static = np.asarray(scene.get('static_obstacles', []), dtype=float).reshape(-1, 3)
    no = len(obstacles)
    f = config["filter"]
    r = np.eye(2)*f["measurement_std"]**2
    predictors = [ObstaclePredictor(f["initial_mean"], np.diag(f["initial_covariance_diagonal"]),
                   acceleration_process_covariance(dt, f["acceleration_std"]), r, dt, n) for _ in obstacles]
    measurement_rng = np.random.default_rng(config["simulation"]["measurement_seed"])
    sampling_rng = np.random.default_rng(config["simulation"]["sampling_seed"])
    solver = IntegratedSolver(config)
    combined_radius = config["loss"]["robot_radius"]+config["loss"]["obstacle_radius"]
    states, truths = [robot.state.copy()], [np.array([o.state for o in obstacles]).reshape(no, 4)]
    controls, records = [], []
    history = {key: [] for key in ("measurements", "estimates", "estimate_covariances", "robot_plans", "planned_controls",
               "slack", "obstacle_means", "obstacle_covariances", "samples", "sigma", "theta", "weights", "risks", "segment_gaps")}
    previous = np.asarray(base.simulation["previous_control"], float)
    reached = lambda: goal_reached(robot.state, goal, config["simulation"]["position_tolerance"], config["simulation"]["speed_tolerance"])
    minimum_gap = float(np.min(np.linalg.norm(robot.state[:2]-truths[0][:, :2], axis=-1)-combined_radius)) if no else float("inf")
    static_gap = (float(np.min(np.linalg.norm(robot.state[:2]-static[:, :2], axis=-1) -
                               config['loss']['robot_radius'] - static[:, 2])) if len(static) else float('inf'))
    collision = min(minimum_gap, static_gap) <= 0
    while not reached() and not collision and len(controls) < config["simulation"]["max_steps"]:
        measurements = np.array([o.observe(measurement_rng, r) for o in obstacles]).reshape(no, 2)
        estimates, covariances, predictions = [], [], []
        for predictor, measurement in zip(predictors, measurements):
            mean, covariance = predictor.update(measurement)
            estimates.append(mean)
            covariances.append(covariance)
            predictions.append(predictor.predict_horizon(n))
        # The solver sees only robot state, goal, actual previous input, and
        # predictions from position measurements. No ground-truth future input.
        result = solver.solve(robot.state, goal, previous, predictions, sampling_rng, static_obstacles=static)
        control = result.controls[0].copy()
        robot.apply(control)
        for obstacle in obstacles:
            obstacle.advance()
        next_truth = np.array([o.state for o in obstacles]).reshape(no, 4)
        gaps = segment_surface_gaps(states[-1][:2], robot.state[:2], truths[-1][:, :2], next_truth[:, :2], combined_radius)
        if no:
            minimum_gap = min(minimum_gap, float(np.min(gaps)))
            collision = bool(np.min(gaps) <= 0)
        if len(static):
            static_gaps = segment_surface_gaps(states[-1][:2], robot.state[:2], static[:, :2], static[:, :2],
                                               config['loss']['robot_radius'] + static[:, 2])
            static_gap = min(static_gap, float(np.min(static_gaps)))
            collision = collision or bool(np.min(static_gaps) <= 0)
        controls.append(control)
        states.append(robot.state.copy())
        truths.append(next_truth)
        context = result.context
        history["measurements"].append(measurements)
        history["estimates"].append(np.array(estimates).reshape(no, 4))
        history["estimate_covariances"].append(np.array(covariances).reshape(no, 4, 4))
        history["robot_plans"].append(result.states)
        history["planned_controls"].append(result.controls)
        history["slack"].append(result.slack)
        history["segment_gaps"].append(gaps)
        if context is not None:
            for key, value in (("obstacle_means", context.mean_states), ("obstacle_covariances", context.cov_states),
                               ("samples", context.samples), ("sigma", context.sigma), ("theta", context.theta), ("weights", context.weights)):
                history[key].append(value)
        history["risks"].append(result.components["risks"])
        records.append({"step": len(controls)-1, "time": (len(controls)-1)*dt,
                        "accepted": result.accepted, "solver_success": result.solver_success,
                        "status": result.status, "message": result.message, "fallback_reason": result.fallback_reason,
                        "objective": result.components["objective"], "goal_cost": result.components["goal_cost"],
                        "control_cost": result.components["control_cost"], "risk_cost": result.components["risk_cost"],
                        "slack_cost": result.components["slack_cost"], "seed_risk": result.seed_risk,
                        "solve_seconds": result.solve_seconds, "iterations": result.iterations, "evaluations": result.evaluations,
                        "warm_started": result.warm_started, "cold_restart": result.cold_restart,
                        "raw_violation": result.raw_violation, "violation": result.violation,
                        "max_slack": float(result.slack.max()) if no else 0.,
                        "max_first_step_slack": float(result.slack[:, 0].max()) if no else 0.,
                        "sample_sha256": hashlib.sha256(context.samples.tobytes()).hexdigest() if no else "",
                        "context_preparations": solver.context_preparations})
        previous = control  # includes actual fallback; cost delta-u must use this
    arrays = {key: np.asarray(value) for key, value in history.items()}
    arrays.update(states=np.asarray(states), obstacle_truth=np.asarray(truths), controls=np.asarray(controls).reshape(-1, 2), goal=goal, dt=np.array(dt))
    t = len(controls)
    # Stable shapes even for an already-arrived/colliding zero-step experiment.
    shapes = {"measurements": (t, no, 2), "estimates": (t, no, 4), "estimate_covariances": (t, no, 4, 4),
              "robot_plans": (t, n+1, 4), "planned_controls": (t, n, 2), "slack": (t, no, n),
              "obstacle_means": (t, no, n, 4), "obstacle_covariances": (t, no, n, 4, 4),
              "samples": (t, no, n, config["model"]["sample_count"], 4),
              "sigma": (t, no, n), "theta": (t, no, n), "weights": (t, no, n, config["model"]["sample_count"]),
              "risks": (t, no, n), "segment_gaps": (t, no)}
    for key, shape in shapes.items():
        arrays[key] = arrays[key].reshape(shape)
    times = np.array([record["solve_seconds"] for record in records])
    reversals = []
    for axis in (0, 1):
        u = arrays["controls"][:, axis]
        active = (np.abs(u[:-1]) > config["validation"]["oscillation_deadband"]) & (np.abs(u[1:]) > config["validation"]["oscillation_deadband"])
        reversals.append(float(np.sum(active & (u[:-1]*u[1:] < 0)) / max(t-1, 1)))
    summary = {"stage": 4, "reached": reached(), "collision": collision,
               "termination": "collision" if collision else "goal_reached" if reached() else "max_steps",
               "steps": t, "simulation_seconds": t*dt,
               "final_distance": float(np.linalg.norm(robot.state[:2]-goal)), "final_speed": float(robot.state[3]),
               "minimum_realized_surface_gap": minimum_gap if no else None,
               "minimum_static_surface_gap": static_gap if len(static) else None,
               "solver_failures": sum(not record["accepted"] for record in records),
               "failure_fraction": sum(not record["accepted"] for record in records)/max(t, 1),
               "max_constraint_violation": max((record["violation"] for record in records), default=0.),
               "max_first_step_slack": max((record["max_first_step_slack"] for record in records), default=0.),
               "max_slack": max((record["max_slack"] for record in records), default=0.),
               "solve_mean_seconds": float(times.mean()) if t else 0., "solve_p95_seconds": float(np.percentile(times, 95)) if t else 0.,
               "solve_max_seconds": float(times.max()) if t else 0., "cycles_exceeding_dt": int(np.sum(times > dt)),
               "acceleration_sign_reversal_fraction": reversals[0], "yaw_sign_reversal_fraction": reversals[1],
               "warm_started_cycles": sum(record["warm_started"] for record in records),
               "risk_evaluation_calls": sum(record["evaluations"] for record in records), "context_preparations": solver.context_preparations}
    return IntegratedRun(arrays, records, summary)


def save_run(run, config, scene, output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output/"closed_loop.npz", **run.arrays)
    for filename, value in (("summary.json", run.summary), ("records.json", run.records),
                            ("config_snapshot.json", serializable_config(config)), ("scene.json", scene)):
        (output/filename).write_text(json.dumps(_json_safe(value), indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    import csv
    if run.records:
        with (output/"solver.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(run.records[0]))
            writer.writeheader()
            writer.writerows(run.records)
    root = Path(__file__).resolve().parents[1]
    sources = [root/"integrated_main.py", root/"integration_config.yaml", *root.glob("integration/*.py"),
               *root.glob("tests/test_integration*.py")]
    meta = {"python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
            "sources_sha256": {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(sources) if path.exists()}}
    (output/"provenance.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
