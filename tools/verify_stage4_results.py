"""Formal Stage 4 gate. Save failure and stop progression if any check fails."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np
from scipy.stats import chi2

# Standalone tool entry: make the existing project modules available explicitly.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mpc.robot_dynamics import rollout
from mpc.mpc_objective import goal_cost, control_cost
from risk.monte_carlo import evaluate_candidate
from risk.spectral_risk import spectral_weights
from prediction.obstacle_predictor import ObstaclePredictor
from prediction.kalman_filter import acceleration_process_covariance
from types import SimpleNamespace


def verify(output, tests, manifest):
    root = Path(__file__).resolve().parents[1]
    errors, details = [], {}
    protected = json.loads(manifest.read_text())
    for name, expected in protected.items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest() != expected:
            errors.append(f"protected file changed: {name}")
    suites = ET.parse(tests).getroot()
    suites = [suites] if suites.tag == "testsuite" else suites.findall("testsuite")
    test_count = sum(int(s.get("tests", 0)) for s in suites)
    if not suites or any(int(s.get("failures", 0))+int(s.get("errors", 0))+int(s.get("skipped", 0)) for s in suites):
        errors.append("unit/regression test suite did not fully pass")
    summaries = json.loads((output/"suite_summary.json").read_text())
    if summaries:
        first_config = json.loads((output/next(iter(summaries))/"config_snapshot.json").read_text())
        if set(summaries) != set(first_config["scenarios"]):
            errors.append("not all predeclared Stage 4 scenarios were run")
    for name, summary in summaries.items():
        try:
            directory = output/name
            cfg = json.loads((directory/"config_snapshot.json").read_text())
            records = json.loads((directory/"records.json").read_text())
            with np.load(directory/"closed_loop.npz") as stored:
                data = {key: stored[key] for key in stored}
            assert all(np.isfinite(v).all() for v in data.values()), "nonfinite saved arrays"
            r0 = data["states"][:-1, None, :2]-data["obstacle_truth"][:-1, :, :2]
            r1 = data["states"][1:, None, :2]-data["obstacle_truth"][1:, :, :2]
            dr = r1-r0
            norm_squared = np.sum(dr**2, axis=-1)
            alpha = np.clip(np.divide(-np.sum(r0*dr, axis=-1), norm_squared, out=np.zeros_like(norm_squared), where=norm_squared > 0), 0, 1)
            radius = cfg["loss"]["robot_radius"]+cfg["loss"]["obstacle_radius"]
            true_gaps = np.linalg.norm(r0+alpha[..., None]*dr, axis=-1)-radius
            np.testing.assert_allclose(true_gaps, data["segment_gaps"], atol=1e-12)
            assert abs(float(true_gaps.min())-summary["minimum_realized_surface_gap"]) < 1e-10
            for covariance in (data["estimate_covariances"], data["obstacle_covariances"]):
                np.testing.assert_allclose(covariance, covariance.swapaxes(-1, -2), atol=1e-12)
                assert np.linalg.eigvalsh(covariance).min() >= -1e-10
            v = cfg["validation"]
            assert summary["reached"] and not summary["collision"], "goal/collision criterion"
            assert summary["minimum_realized_surface_gap"] >= v["minimum_realized_surface_gap"], "realized clearance"
            assert summary["failure_fraction"] <= v["max_failure_fraction"], "too many failed cycles"
            assert summary["max_constraint_violation"] <= cfg["solver"]["constraint_tolerance"], "constraint violation"
            assert max(summary["acceleration_sign_reversal_fraction"], summary["yaw_sign_reversal_fraction"]) <= v["max_sign_reversal_fraction"], "oscillation criterion"
            t, no, n, m, _ = data["samples"].shape
            assert summary["context_preparations"] == t == len(records), "fixed sample lifecycle"
            assert all(r["context_preparations"] == k+1 for k, r in enumerate(records))
            assert len(set(r["sample_sha256"] for r in records)) == t, "contexts not refreshed"
            np.testing.assert_allclose(data["states"], rollout(data["states"][0], data["controls"], cfg["model"]["dt"]), atol=1e-12)
            np.testing.assert_allclose(data["robot_plans"][:, 0], data["states"][:-1], atol=1e-12)
            np.testing.assert_allclose(data["robot_plans"][:, 1], data["states"][1:], atol=1e-12)
            assert np.all(data["robot_plans"][..., 3] >= -1e-10) and np.all(data["robot_plans"][..., 3] <= 1+1e-10)
            assert np.all(np.abs(data["planned_controls"][..., 0]) <= 1+1e-10)
            assert np.all(np.abs(data["planned_controls"][..., 1]) <= 1.5+1e-10)
            f = cfg["filter"]
            predictors = [ObstaclePredictor(f["initial_mean"], np.diag(f["initial_covariance_diagonal"]),
                           acceleration_process_covariance(cfg["model"]["dt"], f["acceleration_std"]), np.eye(2)*f["measurement_std"]**2,
                           cfg["model"]["dt"], n) for _ in range(no)]
            previous = np.array(cfg["base"]["simulation"]["previous_control"])
            max_risk_error, max_objective_error = 0., 0.
            for k in range(t):
                for j, predictor in enumerate(predictors):
                    mean, covariance = predictor.update(data["measurements"][k, j])
                    prediction = predictor.predict_horizon(n)
                    np.testing.assert_allclose(mean, data["estimates"][k, j], atol=1e-12)
                    np.testing.assert_allclose(covariance, data["estimate_covariances"][k, j], atol=1e-12)
                    np.testing.assert_allclose(prediction["mean_states"], data["obstacle_means"][k, j], atol=1e-12)
                    np.testing.assert_allclose(prediction["cov_states"], data["obstacle_covariances"][k, j], atol=1e-12)
                context = SimpleNamespace(samples=data["samples"][k], weights=data["weights"][k])
                states, controls = data["robot_plans"][k], data["planned_controls"][k]
                velocity = states[1:, 3, None]*np.column_stack([np.cos(states[1:, 2]), np.sin(states[1:, 2])])
                risk = evaluate_candidate(states[1:, :2], velocity, context, cfg["loss"])
                max_risk_error = max(max_risk_error, float(np.max(np.abs(risk["risks"]-data["risks"][k]))))
                cost = cfg["base"]["cost"]
                jg = goal_cost(states, data["goal"], cost["goal_weight"])
                jc = control_cost(controls, previous, cost["control_diagonal"], cost["change_diagonal"])
                js = cfg["safety"]["slack_weight"]*np.sum(data["slack"][k]**2)
                objective = jg+jc+cfg["risk"]["weight"]*risk["total_risk"]+js
                max_objective_error = max(max_objective_error, abs(objective-records[k]["objective"]))
                sigma = np.sqrt(np.linalg.eigvalsh(data["obstacle_covariances"][k, ..., :2, :2])[..., -1])
                np.testing.assert_allclose(data["sigma"][k], sigma, atol=1e-12)
                adaptive = cfg["risk"]
                theta = adaptive["theta_min"]+(adaptive["theta_max"]-adaptive["theta_min"])*np.minimum(sigma/adaptive["sigma_ref"], 1)
                np.testing.assert_allclose(data["theta"][k], theta, atol=1e-12)
                for j in range(no):
                    for tau in range(n):
                        np.testing.assert_allclose(data["weights"][k, j, tau], spectral_weights(theta[j, tau], m), atol=1e-12)
                clearance = cfg["loss"]["robot_radius"]+cfg["loss"]["obstacle_radius"]+cfg["safety"]["d_min"]+np.sqrt(chi2.ppf(1-cfg["safety"]["delta"], 2))*sigma
                constraint = np.linalg.norm(states[None, 1:, :2]-data["obstacle_means"][k, ..., :2], axis=-1)-clearance+data["slack"][k]
                assert constraint.min() >= -cfg["solver"]["constraint_tolerance"]
                assert data["slack"][k].min() >= 0
                assert records[k]["sample_sha256"] == hashlib.sha256(data["samples"][k].tobytes()).hexdigest()
                previous = data["controls"][k]
            assert max(max_risk_error, max_objective_error) <= v["algebra_tolerance"], "risk/objective recomputation"
            details[name] = {"passed": True, "max_risk_error": max_risk_error, "max_objective_error": max_objective_error, **summary}
        except (AssertionError, ValueError, KeyError) as exc:
            errors.append(f"{name}: {exc}")
            details[name] = {"passed": False, "error": str(exc), "summary": summary}
    report = {"stage": 4, "passed": not errors, "errors": errors, "test_count": test_count,
              "protected_files_checked": len(protected), "scenarios": details}
    (output/"stage4_gate.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    return not errors


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--tests", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    args = parser.parse_args()
    raise SystemExit(0 if verify(args.output, args.tests, args.manifest) else 1)
