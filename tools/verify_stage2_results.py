"""Verify saved Stage 2 arrays independently; optionally compare Stage 1 replay."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np


def verify(directory, stage1_baseline=None, stage1_run=None):
    summaries = json.loads((directory / "suite_summary.json").read_text())
    results = {}
    root = Path(__file__).resolve().parents[1]
    for name, summary in summaries.items():
        case = directory / name
        cfg = json.loads((case / "config_snapshot.json").read_text())
        dt, n = cfg["model"]["dt"], cfg["model"]["horizon"]
        count = cfg["simulation"]["sample_count"]
        tol = cfg["validation"]["algebra_tolerance"]
        with np.load(case / "prediction_data.npz") as data:
            arrays = {key: data[key] for key in data}
        for key, values in arrays.items():
            assert np.isfinite(values).all(), (name, key)
        shapes = {"times": (count,), "truth": (count, 4), "measurements": (count, 2),
            "estimates": (count, 4), "covariances": (count, 4, 4), "gains": (count, 4, 2),
            "innovations": (count, 2), "innovation_covariances": (count, 2, 2),
            "mean_states": (count, n, 4), "cov_states": (count, n, 4, 4),
            "mean_positions": (count, n, 2), "mean_velocities": (count, n, 2), "cov_positions": (count, n, 2, 2)}
        assert {key: value.shape for key, value in arrays.items()} == shapes, name
        with np.load(case / "matrices.npz") as matrices:
            a, h, q, r = (matrices[key] for key in ("A", "H", "Q", "R"))
        np.testing.assert_array_equal(a, [[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]])
        np.testing.assert_array_equal(h, [[1, 0, 0, 0], [0, 1, 0, 0]])
        g = np.vstack([.5*dt**2*np.eye(2), dt*np.eye(2)])
        np.testing.assert_allclose(q, cfg["filter"]["acceleration_std"]**2 * g @ g.T, atol=tol)
        np.testing.assert_allclose(r, cfg["filter"]["measurement_std"]**2 * np.eye(2), atol=tol)
        initial_truth = np.asarray(cfg["simulation"]["true_initial_state"])
        np.testing.assert_allclose(arrays["truth"][:, :2], initial_truth[:2]+arrays["times"][:, None]*initial_truth[2:], atol=tol)
        np.testing.assert_allclose(arrays["truth"][:, 2:], np.tile(initial_truth[2:], (count, 1)), atol=tol)
        np.testing.assert_array_equal(arrays["mean_positions"], arrays["mean_states"][..., :2])
        np.testing.assert_array_equal(arrays["mean_velocities"], arrays["mean_states"][..., 2:])
        np.testing.assert_array_equal(arrays["cov_positions"], arrays["cov_states"][..., :2, :2])
        max_error = 0.
        for tau in range(1, n+1):
            expected_mean = arrays["estimates"].copy()
            expected_mean[:, :2] += tau*dt*expected_mean[:, 2:]
            np.testing.assert_allclose(arrays["mean_states"][:, tau-1], expected_mean, atol=tol, rtol=0)
            power = np.linalg.matrix_power(a, tau)
            noise_sum = sum(np.linalg.matrix_power(a, i) @ q @ np.linalg.matrix_power(a, i).T for i in range(tau))
            expected_cov = power @ arrays["covariances"] @ power.T + noise_sum
            error = float(np.max(np.abs(expected_cov - arrays["cov_states"][:, tau-1])))
            assert error <= tol, (name, tau, error)
            max_error = max(max_error, error)
        all_cov = np.concatenate([arrays["covariances"], arrays["cov_states"].reshape(-1, 4, 4)])
        np.testing.assert_allclose(all_cov, all_cov.transpose(0, 2, 1), atol=tol, rtol=0)
        min_eigenvalue = float(np.linalg.eigvalsh(all_cov).min())
        assert min_eigenvalue >= -cfg["validation"]["covariance_tolerance"], name
        burn = cfg["simulation"]["burn_in_samples"]
        for key, errors in (("measurement_position_rmse", arrays["measurements"]-arrays["truth"][:, :2]),
                            ("estimated_position_rmse", arrays["estimates"][:, :2]-arrays["truth"][:, :2]),
                            ("estimated_velocity_rmse", arrays["estimates"][:, 2:]-arrays["truth"][:, 2:])):
            actual = float(np.sqrt(np.mean(np.sum(errors[burn:]**2, axis=1))))
            assert abs(actual-summary[key]) <= tol, (name, key)
        assert summary["passed"], name
        provenance = json.loads((case / "provenance.json").read_text())
        for filename, expected in provenance["sources_sha256"].items():
            assert hashlib.sha256((root / filename).read_bytes()).hexdigest() == expected, filename
        results[name] = {"passed": True, "max_horizon_covariance_error": max_error,
                         "minimum_covariance_eigenvalue": min_eigenvalue}
    preservation_path = directory / "stage1_preservation.json"
    preservation = None
    if preservation_path.exists():
        manifest = json.loads(preservation_path.read_text())
        for filename, expected in manifest.items():
            assert hashlib.sha256((root / filename).read_bytes()).hexdigest() == expected, filename
        preservation = {"unchanged": True, "original_files_checked": len(manifest)}
    replay = None
    if (stage1_baseline is None) != (stage1_run is None):
        raise ValueError("provide both Stage 1 baseline and replay directories")
    if stage1_baseline is not None:
        baseline = json.loads((stage1_baseline / "suite_summary.json").read_text())
        fresh = json.loads((stage1_run / "suite_summary.json").read_text())
        assert baseline.keys() == fresh.keys()
        atol = next(iter(json.loads((directory / name / "config_snapshot.json").read_text())["validation"]["regression_atol"] for name in summaries))
        largest = 0.
        for name in baseline:
            assert fresh[name]["reached"] and fresh[name]["solver_failures"] == 0, name
            with np.load(stage1_baseline / name / "trajectory.npz") as a, np.load(stage1_run / name / "trajectory.npz") as b:
                for key in ("states", "controls", "predictions", "goal", "dt"):
                    np.testing.assert_allclose(a[key], b[key], atol=atol, rtol=0)
                    if a[key].size:
                        largest = max(largest, float(np.max(np.abs(a[key]-b[key]))))
        replay = {"passed": True, "scenarios": len(baseline), "maximum_numeric_difference": largest}
    report = {"stage2_scenarios": results, "stage1_preservation": preservation, "stage1_replay": replay}
    (directory / "independent_verification.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"PASS: {len(results)} Stage 2 scenarios; saved arrays, statistics and provenance verified")
    if preservation:
        print(f"PASS: {preservation['original_files_checked']} original Stage 1 source/test files unchanged")
    if replay:
        print(f"PASS: {replay['scenarios']} Stage 1 scenarios match baseline; max difference={replay['maximum_numeric_difference']:.3g}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--stage1-baseline", type=Path)
    parser.add_argument("--stage1-run", type=Path)
    args = parser.parse_args()
    verify(args.directory, args.stage1_baseline, args.stage1_run)
