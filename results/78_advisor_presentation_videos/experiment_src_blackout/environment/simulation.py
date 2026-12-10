"""Noiseless Stage 1 plant, receding horizon execution and reproducible records."""
from dataclasses import dataclass
import csv
import hashlib
import json
from pathlib import Path
import platform

import numpy as np
import scipy

from mpc.mpc_solver import MPCSolver
from .robot import Robot


def goal_reached(state, goal, position_tolerance, speed_tolerance):
    state, goal = np.asarray(state), np.asarray(goal)
    return bool(np.linalg.norm(state[:2] - goal) <= position_tolerance and abs(state[3]) <= speed_tolerance)


@dataclass
class SimulationResult:
    states: np.ndarray
    controls: np.ndarray
    predictions: np.ndarray
    records: list
    summary: dict


def simulate(config, initial_state=None, goal=None, on_step=None):
    sim = config.simulation
    robot = Robot(np.array(sim["initial_state"] if initial_state is None else initial_state, dtype=float), config.model["dt"])
    goal = np.array(sim["goal"] if goal is None else goal, dtype=float)
    previous = np.array(sim["previous_control"], dtype=float)
    # Validate even if already arrived, before any solver call.
    if robot.state.shape != (4,) or goal.shape != (2,) or not np.isfinite(robot.state).all() or not np.isfinite(goal).all():
        raise ValueError("invalid initial state or goal")
    if not config.limits["speed"][0] <= robot.state[3] <= config.limits["speed"][1]:
        raise ValueError("initial speed outside bounds")
    solver = MPCSolver(config)
    states, controls, predictions, records = [robot.state.copy()], [], [], []
    reached = lambda s: goal_reached(s, goal, sim["position_tolerance"], sim["speed_tolerance"])
    while not reached(robot.state) and len(controls) < sim["max_steps"]:
        result = solver.solve(robot.state, goal, previous)
        u = result.controls[0].copy()
        next_state = robot.apply(u)
        controls.append(u)
        predictions.append(result.predicted_states.copy())
        states.append(next_state)
        records.append({
            "step": len(controls) - 1, "time": (len(controls) - 1) * config.model["dt"],
            "a": float(u[0]), "omega": float(u[1]),
            "distance_before": float(np.linalg.norm(states[-2][:2] - goal)),
            "distance_after": float(np.linalg.norm(next_state[:2] - goal)),
            "accepted": result.accepted, "solver_success": result.solver_success,
            "status": result.status, "message": result.message,
            "objective": result.objective, "goal_cost": result.goal_cost, "control_cost": result.control_cost,
            "solve_seconds": result.solve_seconds, "iterations": result.iterations,
            "raw_constraint_violation": result.raw_constraint_violation,
            "constraint_violation": result.constraint_violation,
            "warm_started": result.warm_started, "seed_objective": result.seed_objective,
            "cold_restart": result.cold_restart,
        })
        previous = u  # Actual applied control, including fallback, for next delta-u.
        if on_step is not None:
            on_step(np.asarray(states), np.asarray(controls), result, goal)
    states = np.asarray(states)
    controls = np.asarray(controls).reshape(-1, 2)
    predictions = np.asarray(predictions).reshape(-1, config.model["horizon"] + 1, 4)
    solve_times = np.array([r["solve_seconds"] for r in records])
    distance = np.linalg.norm(states[:, :2] - goal, axis=1)
    summary = {
        "stage": 1, "reached": reached(robot.state),
        "termination": "goal_reached" if reached(robot.state) else "max_steps",
        "initial_state": states[0].tolist(), "goal": goal.tolist(), "final_state": states[-1].tolist(),
        "steps": len(controls), "simulation_seconds": len(controls) * config.model["dt"],
        "final_distance": float(distance[-1]), "final_speed": float(states[-1, 3]),
        "path_length": float(np.linalg.norm(np.diff(states[:, :2], axis=0), axis=1).sum()),
        "solver_failures": sum(not r["accepted"] for r in records),
        "cold_restarts": sum(r["cold_restart"] for r in records),
        "max_constraint_violation": max([r["constraint_violation"] for r in records], default=0.),
        "solve_mean_seconds": float(solve_times.mean()) if records else 0.,
        "solve_p95_seconds": float(np.percentile(solve_times, 95)) if records else 0.,
        "solve_max_seconds": float(solve_times.max()) if records else 0.,
        "cycles_exceeding_dt": int(np.sum(solve_times > config.model["dt"])),
        "distance_increase_steps": int(np.sum(np.diff(distance) > 1e-6)),
    }
    return SimulationResult(states, controls, predictions, records, summary)


def _json_safe(value):
    if isinstance(value, dict):
        return {k: _json_safe(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_json_safe(v) for v in value]
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def save_result(result, config, output_dir):
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(directory / "trajectory.npz", states=result.states, controls=result.controls,
                        predictions=result.predictions, goal=np.array(result.summary["goal"]), dt=config.model["dt"])
    with (directory / "states.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["time", "x", "y", "psi", "v", "goal_distance"])
        for k, state in enumerate(result.states):
            writer.writerow([k * config.model["dt"], *state, np.linalg.norm(state[:2] - result.summary["goal"])])
    if result.records:
        with (directory / "controls_solver.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(result.records[0]))
            writer.writeheader()
            writer.writerows(result.records)
    for filename, value in (("summary.json", result.summary), ("config_snapshot.json", config.as_dict()),
                            ("solver_records.json", result.records)):
        (directory / filename).write_text(json.dumps(_json_safe(value), indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    root = Path(__file__).resolve().parents[1]
    source_files = sorted([root / "main.py", root / "settings.py", *root.glob("mpc/*.py"),
                           *root.glob("environment/*.py"), *root.glob("visualization/*.py")])
    metadata = {"python": platform.python_version(), "numpy": np.__version__, "scipy": scipy.__version__,
                "platform": platform.platform(),
                "sources_sha256": {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest()
                                   for p in source_files if p.exists()}}
    (directory / "provenance.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
