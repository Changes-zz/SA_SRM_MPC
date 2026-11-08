"""Two controlled comparisons using the unmodified closed-loop simulator."""
from contextlib import nullcontext
from copy import deepcopy
from dataclasses import replace
from time import perf_counter
from unittest.mock import patch
import numpy as np
from integration import simulation
from integration.solver import IntegratedSolver
from integration.settings import serializable_config
from risk.spectral_risk import spectral_weights


def immutable(array):
    array = np.ascontiguousarray(array, dtype=float)
    return np.frombuffer(array.tobytes(), dtype=float).reshape(array.shape)


class FixedThetaSolver(IntegratedSolver):
    """Validation-only adapter: replace theta/weights after the original sampler.

    The original adaptive formula requires theta_max > theta_min; do not alter
    that formula or pretend equal endpoints are valid. Sampling, sigma and
    Gaussian safety margins stay identical. No additional RNG draw is made.
    """
    def __init__(self, config, fixed_theta):
        if not np.isfinite(fixed_theta) or fixed_theta < 0:
            raise ValueError("fixed theta must be finite and nonnegative")
        super().__init__(config)
        self.fixed_theta = float(fixed_theta)

    def prepare_context(self, predictions, rng):
        context = super().prepare_context(predictions, rng)
        if context is None:
            return None
        theta = np.full(context.theta.shape, self.fixed_theta)
        weights = np.broadcast_to(spectral_weights(self.fixed_theta, context.samples.shape[-2]), context.weights.shape)
        return replace(context, theta=immutable(theta), weights=immutable(weights))


def different_paths(a, b, prefix=""):
    """Exact config comparison, including lists and the serialized base Config."""
    if isinstance(a, dict) and isinstance(b, dict):
        paths = []
        for key in sorted(set(a) | set(b)):
            path = f"{prefix}.{key}" if prefix else key
            paths.extend([path] if key not in a or key not in b else different_paths(a[key], b[key], path))
        return paths
    return [] if a == b else [prefix]


def variant_config(config, variant):
    if variant not in ("full", "lambda_zero", "fixed_theta"):
        raise ValueError("unknown comparison variant")
    trial = deepcopy(config)
    if variant == "lambda_zero":
        trial["risk"]["weight"] = 0.
    expected = ["risk.weight"] if variant == "lambda_zero" else []
    assert different_paths(serializable_config(config), serializable_config(trial)) == expected
    return trial


def run_variant(config, scene, variant, fixed_theta):
    trial = variant_config(config, variant)
    # Scope the factory injection to this sequential validation call. The full
    # and lambda=0 arms invoke the original simulator and solver directly.
    factory = lambda cfg: FixedThetaSolver(cfg, fixed_theta)
    adapter = patch.object(simulation, "IntegratedSolver", factory) if variant == "fixed_theta" else nullcontext()
    with adapter:
        start = perf_counter()
        run = simulation.run_simulation(trial, scene)
        elapsed = perf_counter()-start
    return run, trial, elapsed


def metric_summary(run, config, pipeline_seconds):
    data, records, summary = run.arrays, run.records, run.summary
    controls = data["controls"]
    previous = np.asarray(config["base"].simulation["previous_control"])
    delta = np.diff(np.vstack([previous, controls]), axis=0)
    raw_failed = sum(not r["solver_success"] for r in records)
    guards = sum(r["solver_success"] and not r["accepted"] for r in records)
    return {**summary,
            "arrival_seconds": summary["simulation_seconds"] if summary["reached"] else None,
            "path_length_m": float(np.linalg.norm(np.diff(data["states"][:, :2], axis=0), axis=1).sum()),
            "acceleration_total_variation": float(np.abs(delta[:, 0]).sum()),
            "yaw_rate_total_variation": float(np.abs(delta[:, 1]).sum()),
            "acceleration_delta_squared_sum": float(np.sum(delta[:, 0]**2)),
            "yaw_rate_delta_squared_sum": float(np.sum(delta[:, 1]**2)),
            "raw_solver_failures": raw_failed,
            "successful_solver_guard_rejections": guards,
            "fallback_count": raw_failed+guards,
            "pipeline_wall_seconds": pipeline_seconds,
            "pipeline_average_seconds": pipeline_seconds/max(len(controls), 1)}


def pair_fairness(full, other, variant, base_config, other_config):
    a, b = full.arrays, other.arrays
    t = min(len(a["controls"]), len(b["controls"]))
    if t == 0:
        raise ValueError("comparison has no common executed cycles")
    equality = {}
    for key in ("measurements", "estimates", "estimate_covariances", "obstacle_means", "obstacle_covariances", "samples", "sigma"):
        np.testing.assert_array_equal(a[key][:t], b[key][:t], err_msg=key)
        equality[key] = 0.
    np.testing.assert_array_equal(a["obstacle_truth"][:t+1], b["obstacle_truth"][:t+1])
    np.testing.assert_array_equal(a["states"][0], b["states"][0])
    equality["obstacle_truth"] = 0.
    if variant == "lambda_zero":
        for key in ("theta", "weights"):
            np.testing.assert_array_equal(a[key][:t], b[key][:t], err_msg=key)
            equality[key] = 0.
    changes = different_paths(serializable_config(base_config), serializable_config(other_config))
    assert changes == (["risk.weight"] if variant == "lambda_zero" else [])
    separation = np.linalg.norm(a["states"][:t+1, :2]-b["states"][:t+1, :2], axis=1)
    return {"passed": True, "common_cycles": t, "common_seconds": t*float(a["dt"]),
            "config_changed_paths": changes,
            "adapter_changed_fields": ["theta", "weights"] if variant == "fixed_theta" else [],
            "exogenous_max_absolute_errors": equality,
            "maximum_time_aligned_position_difference_m": float(separation.max()),
            "rms_time_aligned_position_difference_m": float(np.sqrt(np.mean(separation**2))),
            "maximum_acceleration_difference": float(np.abs(a["controls"][:t, 0]-b["controls"][:t, 0]).max()),
            "maximum_yaw_rate_difference": float(np.abs(a["controls"][:t, 1]-b["controls"][:t, 1]).max()),
            "scope": "exact common prefix; each controller terminates independently on arrival/collision/max_steps"}
