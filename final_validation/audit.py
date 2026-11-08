"""Disk-based, formula-level checks; comparison outcomes are not pass criteria."""
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET
import numpy as np
from scipy.stats import chi2
from tools.verify_stage3_results import reference_loss


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def check_manifest(root, manifest):
    contents = json.loads(Path(manifest).read_text())
    changed = [name for name, expected in contents.items()
               if not (root/name).is_file() or hashlib.sha256((root/name).read_bytes()).hexdigest() != expected]
    return {"passed": not changed, "files_checked": len(contents), "changed": changed}


def test_status(path):
    root = ET.parse(path).getroot()
    suites = [root] if root.tag == "testsuite" else root.findall("testsuite")
    totals = {key: sum(int(s.get(key, 0)) for s in suites) for key in ("tests", "failures", "errors", "skipped")}
    return {**totals, "passed": bool(totals["tests"]) and not any(totals[k] for k in ("failures", "errors", "skipped"))}


def reverify_archive(root, output, tests):
    """Run the existing independent verifiers on copies, preserving old outputs."""
    from tools.verify_results import verify as verify1
    from tools.verify_stage2_results import verify as verify2
    from tools.verify_stage3_results import verify as verify3
    from tools.verify_stage4_results import verify as verify4
    copies = {}
    for key, source in (("stage1", "stage1_validated"), ("stage2", "stage2_validated"),
                        ("stage3", "stage3_validated"), ("stage4", "stage4_validation"), ("stage5", "stage5_validation")):
        destination = output/"archive_audit"/key
        shutil.copytree(root/"results"/source, destination,
                        ignore=shutil.ignore_patterns("*.png", "*.gif", "*.mp4"))
        copies[key] = destination
    buffer = io.StringIO()
    with redirect_stdout(buffer):
        verify1(copies["stage1"])
        verify2(copies["stage2"], root/"results/stage1_validated", root/"results/stage2_validated/stage1_regression")
        verify3(copies["stage3"])
        for key in ("stage4", "stage5"):
            if not verify4(copies[key], tests, root/"stage45_work/preservation_manifest.json"):
                raise AssertionError(f"archived {key} numerical gate failed")
            report = json.loads((copies[key]/"stage4_gate.json").read_text())
            write_json(copies[key]/"fresh_numerical_audit.json", report)
    (output/"archive_audit/verifier_log.txt").write_text(buffer.getvalue(), encoding="utf-8")
    return {"passed": True, "stage1_scenarios": 8, "stage2_scenarios": 9, "stage3": "independent loss/weights/quadrature",
            "stage4_scenarios": 2, "stage5_scenarios": 5,
            "scope": "numerical replay of archived artifacts; archived timing is historical, not newly benchmarked"}


def independent_case_audit(directory, variant, fixed_theta):
    """Recompute CV/KF, loss, weights, cost, constraints and physical intervals."""
    directory = Path(directory)
    cfg = json.loads((directory/"config_snapshot.json").read_text())
    scene = json.loads((directory/"scene.json").read_text())
    records = json.loads((directory/"records.json").read_text())
    summary = json.loads((directory/"summary.json").read_text())
    with np.load(directory/"closed_loop.npz") as stored:
        d = {key: stored[key] for key in stored}
    assert all(np.isfinite(v).all() for v in d.values())
    t, no, n, m, dimension = d["samples"].shape
    assert dimension == 4 and t == len(records) and n == cfg["model"]["horizon"] and m == cfg["model"]["sample_count"]
    dt = cfg["model"]["dt"]
    errors = {key: 0. for key in ("plant", "kf_mean", "kf_covariance", "forecast_mean", "forecast_covariance", "risk", "objective", "sigma", "theta", "weights")}
    def close(name, actual, expected, tol=1e-10):
        error = float(np.max(np.abs(np.asarray(actual)-expected))) if np.size(actual) else 0.
        errors[name] = max(errors[name], error)
        assert error <= tol, (name, error)
    # Unicycle forward Euler, both executed and all saved planned states.
    for states, controls in ((d["states"], d["controls"]), (d["robot_plans"], d["planned_controls"])):
        old = states[..., :-1, :]
        expected = old.copy()
        expected[..., 0] += dt*old[..., 3]*np.cos(old[..., 2])
        expected[..., 1] += dt*old[..., 3]*np.sin(old[..., 2])
        expected[..., 2] += dt*controls[..., 1]
        expected[..., 3] += dt*controls[..., 0]
        close("plant", states[..., 1:, :], expected)
    close("plant", d["robot_plans"][:, 0], d["states"][:-1])
    close("plant", d["robot_plans"][:, 1], d["states"][1:])
    close("plant", d["states"][0], np.asarray(scene["initial_state"]))
    truth0 = np.asarray(scene["obstacles"])
    truth = np.broadcast_to(truth0, (t+1, no, 4)).copy()
    truth[..., :2] += np.arange(t+1)[:, None, None]*dt*truth0[None, :, 2:]
    close("plant", d["obstacle_truth"], truth)
    # Independent linear Gaussian update, covariance via Gaussian conditioning.
    a = np.eye(4)
    a[:2, 2:] = dt*np.eye(2)
    h = np.eye(4)[:2]
    f = cfg["filter"]
    g = np.vstack([.5*dt**2*np.eye(2), dt*np.eye(2)])
    q, r = f["acceleration_std"]**2*g@g.T, f["measurement_std"]**2*np.eye(2)
    means = np.tile(f["initial_mean"], (no, 1)).astype(float)
    covs = np.tile(np.diag(f["initial_covariance_diagonal"]), (no, 1, 1))
    previous = np.asarray(cfg["base"]["simulation"]["previous_control"], float)
    smallest_constraint = float("inf")
    radius = cfg["loss"]["robot_radius"]+cfg["loss"]["obstacle_radius"]
    for k in range(t):
        for j in range(no):
            if k:
                means[j] = a@means[j]
                covs[j] = a@covs[j]@a.T+q
            gain = np.linalg.solve(h@covs[j]@h.T+r, h@covs[j]).T
            means[j] += gain@(d["measurements"][k, j]-h@means[j])
            covs[j] = covs[j]-gain@h@covs[j]
            covs[j] = .5*(covs[j]+covs[j].T)
        close("kf_mean", d["estimates"][k], means)
        close("kf_covariance", d["estimate_covariances"][k], covs)
        for tau in range(1, n+1):
            power = np.linalg.matrix_power(a, tau)
            noise = sum(np.linalg.matrix_power(a, i)@q@np.linalg.matrix_power(a, i).T for i in range(tau))
            close("forecast_mean", d["obstacle_means"][k, :, tau-1], means@power.T)
            close("forecast_covariance", d["obstacle_covariances"][k, :, tau-1], power@covs@power.T+noise)
        sigma = np.sqrt(np.maximum(np.linalg.eigvalsh(d["obstacle_covariances"][k, ..., :2, :2])[..., -1], 0))
        risk_cfg = cfg["risk"]
        theta = np.full_like(sigma, fixed_theta) if variant == "fixed_theta" else risk_cfg["theta_min"]+(risk_cfg["theta_max"]-risk_cfg["theta_min"])*np.minimum(sigma/risk_cfg["sigma_ref"], 1)
        close("sigma", d["sigma"][k], sigma)
        close("theta", d["theta"][k], theta)
        u = np.arange(m+1)/m
        weight = np.empty((*theta.shape, m))
        for j in range(no):
            for tau in range(n):
                th = theta[j, tau]
                weight[j, tau] = np.diff(np.exp(th*u))/np.expm1(th) if th else np.full(m, 1/m)
        close("weights", d["weights"][k], weight)
        np.testing.assert_allclose(weight.sum(axis=-1), 1, atol=1e-12)
        assert np.all(weight >= 0) and np.all(np.diff(weight, axis=-1) >= -1e-12)
        states, controls, samples = d["robot_plans"][k], d["planned_controls"][k], d["samples"][k]
        velocity = states[1:, 3, None]*np.column_stack([np.cos(states[1:, 2]), np.sin(states[1:, 2])])
        losses = reference_loss(states[None, 1:, None, :2], velocity[None, :, None, :], samples[..., :2], samples[..., 2:], cfg["loss"])
        assert losses.min() >= 0 and losses.max() <= 1+cfg["loss"]["kappa"]
        risks = np.sum(np.sort(losses, axis=-1)*weight, axis=-1)
        close("risk", d["risks"][k], risks)
        costs = cfg["base"]["cost"]
        delta = np.diff(np.vstack([previous, controls]), axis=0)
        jg = costs["goal_weight"]*np.sum((states[1:, :2]-d["goal"])**2)
        jc = np.sum(controls**2*np.asarray(costs["control_diagonal"]))+np.sum(delta**2*np.asarray(costs["change_diagonal"]))
        js = cfg["safety"]["slack_weight"]*np.sum(d["slack"][k]**2)
        jr = float(risks.sum())
        objective = jg+jc+risk_cfg["weight"]*jr+js
        close("objective", records[k]["objective"], objective, 1e-6)
        for name, expected in (("goal_cost", jg), ("control_cost", jc), ("risk_cost", jr), ("slack_cost", js)):
            close("objective", records[k][name], expected, 1e-6)
        gap = np.linalg.norm(states[None, 1:, :2]-d["obstacle_means"][k, ..., :2], axis=-1)-radius
        residual = gap-cfg["safety"]["d_min"]-np.sqrt(chi2.ppf(1-cfg["safety"]["delta"], 2))*sigma+d["slack"][k]
        smallest_constraint = min(smallest_constraint, float(residual.min()))
        assert residual.min() >= -cfg["solver"]["constraint_tolerance"] and d["slack"][k].min() >= 0
        if records[k]["accepted"]:
            assert d["slack"][k, :, 0].max() <= cfg["safety"]["first_step_slack_limit"]
            assert gap[:, 0].min() >= cfg["safety"]["first_step_min_surface_gap"]
        else:
            assert not records[k]["warm_started"] or k > 0
            assert records[k]["fallback_reason"]
            # Brake at the most negative acceleration that preserves v>=v_min.
            braking = max(cfg["base"]["limits"]["acceleration"][0], (cfg["base"]["limits"]["speed"][0]-d["states"][k, 3])/dt)
            np.testing.assert_allclose(d["controls"][k], [braking, 0], atol=1e-10)
            if k+1 < t:
                assert not records[k+1]["warm_started"], "failed cache reused"
        assert records[k]["context_preparations"] == k+1
        assert records[k]["sample_sha256"] == hashlib.sha256(samples.tobytes()).hexdigest()
        previous = d["controls"][k]
    for axis, name in ((0, "acceleration"), (1, "yaw_rate")):
        low, high = cfg["base"]["limits"][name]
        assert d["planned_controls"][..., axis].min() >= low-1e-10 and d["planned_controls"][..., axis].max() <= high+1e-10
    low, high = cfg["base"]["limits"]["speed"]
    assert d["robot_plans"][..., 3].min() >= low-1e-10 and d["robot_plans"][..., 3].max() <= high+1e-10
    minimum_eigenvalue = float("inf")
    maximum_asymmetry = 0.
    for p in (d["estimate_covariances"], d["obstacle_covariances"]):
        maximum_asymmetry = max(maximum_asymmetry, float(np.abs(p-p.swapaxes(-1, -2)).max()))
        minimum_eigenvalue = min(minimum_eigenvalue, float(np.linalg.eigvalsh(p).min()))
    assert maximum_asymmetry <= 1e-12 and minimum_eigenvalue >= -1e-12
    # Closest relative point on each actual execution interval, not just frames.
    rel0 = d["states"][:-1, None, :2]-d["obstacle_truth"][:-1, :, :2]
    rel1 = d["states"][1:, None, :2]-d["obstacle_truth"][1:, :, :2]
    dr = rel1-rel0
    denominator = np.sum(dr**2, axis=-1)
    alpha = np.clip(np.divide(-np.sum(rel0*dr, axis=-1), denominator, out=np.zeros_like(denominator), where=denominator > 0), 0, 1)
    gaps = np.linalg.norm(rel0+alpha[..., None]*dr, axis=-1)-radius
    np.testing.assert_allclose(gaps, d["segment_gaps"], atol=1e-12)
    assert abs(float(gaps.min())-summary["minimum_realized_surface_gap"]) < 1e-10
    assert bool(gaps.min() <= 0) == summary["collision"]
    reached = np.linalg.norm(d["states"][-1, :2]-d["goal"]) <= cfg["simulation"]["position_tolerance"] and abs(d["states"][-1, 3]) <= cfg["simulation"]["speed_tolerance"]
    assert reached == summary["reached"]
    assert summary["solver_failures"] == sum(not row["accepted"] for row in records)
    return {"passed": True, "cycles": t, "maximum_absolute_errors": errors,
            "minimum_constraint_residual": smallest_constraint, "maximum_covariance_asymmetry": maximum_asymmetry,
            "minimum_covariance_eigenvalue": minimum_eigenvalue,
            "scope": "numerical correctness; no criterion that the full algorithm must beat a control arm"}
