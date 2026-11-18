"""Audit the saved, rejected optimization attempt without rerunning control."""
import csv
import importlib
import json
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.validate_performance_optimization import frozen_module, write_json, digest


def read_case(path):
    with np.load(path/"closed_loop.npz") as data:
        arrays = {k: data[k] for k in data.files}
    records = json.loads((path/"records.json").read_text())
    calls = json.loads((path/"scipy_calls.json").read_text())
    return arrays, records, calls


def differences(a, b, atol=1e-12, rtol=1e-12):
    errors = {}
    for key in a:
        assert a[key].shape == b[key].shape, key
        errors[key] = float(np.max(np.abs(a[key]-b[key]))) if a[key].size else 0.
    position = np.linalg.norm(a["states"][:, :2]-b["states"][:, :2], axis=-1)
    control_errors = np.abs(a["controls"]-b["controls"])
    changed = np.flatnonzero(np.any(control_errors > atol+rtol*np.abs(b["controls"]), axis=1))
    return {"maximum_array_errors": errors,
        "maximum_robot_position_difference_m": float(position.max()),
        "maximum_prediction_position_difference_m": float(np.linalg.norm(a["robot_plans"][..., :2]-b["robot_plans"][..., :2], axis=-1).max()),
        "maximum_acceleration_difference": float(control_errors[:, 0].max()),
        "maximum_yaw_rate_difference": float(control_errors[:, 1].max()),
        "first_differing_control_cycle_zero_based": int(changed[0]) if len(changed) else None,
        "within_tolerance": all(np.allclose(a[k], b[k], atol=atol, rtol=rtol) for k in a)}


def time_row(records, calls, label):
    ms = np.array([r["solve_seconds"] for r in records])*1000
    return {"variant": label, "cycles": len(ms), "mean_ms": float(ms.mean()),
        "p50_ms": float(np.percentile(ms, 50)), "p95_ms": float(np.percentile(ms, 95)),
        "p99_ms": float(np.percentile(ms, 99)), "max_ms": float(ms.max()),
        "over_100ms": int(np.sum(ms > 100)), "over_100ms_percent": float(np.mean(ms > 100)*100),
        "nfev": sum(c["nfev"] for c in calls), "njev": sum(c["njev"] for c in calls),
        "iterations": sum(c["nit"] for c in calls), "unique_evaluations": sum(r["evaluations"] for r in records),
        "accepted": sum(r["accepted"] for r in records), "raw_success": sum(r["solver_success"] for r in records),
        "maximum_constraint_violation": max(r["violation"] for r in records)}


def algebra(output):
    from tests.test_integration_math import setup_problem
    old = importlib.import_module(frozen_module(output, "baseline").__package__+".evaluation")
    new = importlib.import_module(frozen_module(output, "optimized").__package__+".evaluation")
    cfg, ctx, _, x = setup_problem()
    rng = np.random.default_rng(2301)
    errors, exact = {}, True
    for _ in range(50):
        xx = x.copy()
        xx[:40] += rng.normal(0, .1, 40)
        a = old.CycleProblem([0, 0, .1, .4], [4, 1], [.1, .05], ctx, cfg).evaluate(xx)
        problem = new.CycleProblem([0, 0, .1, .4], [4, 1], [.1, .05], ctx, cfg)
        problem.evaluate_values(xx)
        b = problem.evaluate(xx)
        assert set(a) == set(b) and problem.evaluations == 1
        for key in a:
            np.testing.assert_allclose(a[key], b[key], atol=1e-12, rtol=1e-12, err_msg=key)
            diff = float(np.max(np.abs(np.asarray(a[key])-b[key]))) if np.asarray(a[key]).size else 0.
            errors[key] = max(errors.get(key, 0), diff)
            exact &= np.array_equal(a[key], b[key])
    return {"passed": True, "points": 50, "bitwise_equal": bool(exact), "maximum_errors": errors}


def plot(output, a, b, ra, rb):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if font.exists():
        plt.rcParams["font.family"] = FontProperties(fname=str(font)).get_name()
    plt.rcParams["axes.unicode_minus"] = False
    fig, axs = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
    for arr, records, label, color in ((a, ra, "原实现", "#1769AA"), (b, rb, "候选改动（已撤销）", "#DE8A23")):
        t = np.arange(len(records))*.1
        axs[0, 0].plot(arr["states"][:, 0], arr["states"][:, 1], label=label, color=color)
        axs[0, 1].plot(t, np.array([r["solve_seconds"] for r in records])*1000, color=color, label=label)
        axs[1, 0].step(t, arr["controls"][:, 1], where="post", color=color, label=label)
    axs[0, 0].scatter(*a["goal"], marker="*", color="black", s=70)
    axs[0, 0].set(xlabel="x（m）", ylabel="y（m）", title="交叉障碍物场景：实际轨迹近似重合")
    axs[0, 0].axis("equal")
    axs[0, 1].axhline(100, color="#C93B43", linestyle="--", label="100 ms 参考线")
    axs[0, 1].set(xlabel="仿真时间（s）", ylabel="单次求解耗时（ms）", title="首组对照，未完成重复测量")
    axs[1, 0].set(xlabel="仿真时间（s）", ylabel="ω（rad/s）", title="执行角速度存在数值差异")
    t = np.arange(len(a["states"]))*float(a["dt"])
    axs[1, 1].plot(t, 1000*np.linalg.norm(a["states"][:, :2]-b["states"][:, :2], axis=-1), color="#C93B43")
    axs[1, 1].set(xlabel="仿真时间（s）", ylabel="机器人位置差（mm）", title="最大位置差约 0.390 mm；一致性验收未通过")
    for ax in axs.flat:
        ax.grid(alpha=.25)
    for ax in axs.flat[:3]:
        ax.legend(fontsize=9)
    fig.suptitle("性能优化候选：有耗时下降，但未通过数值门槛，已恢复原代码", fontsize=16)
    fig.savefig(output/"rejected_candidate_comparison.png", dpi=180)
    plt.close(fig)


def summarize(output):
    a, ra, ca = read_case(output/"paired_1/crossing/baseline")
    b, rb, cb = read_case(output/"paired_1/crossing/optimized")
    rows = [time_row(ra, ca, "baseline"), time_row(rb, cb, "rejected_candidate")]
    comparison = differences(a, b)
    comparison.update(scene="crossing", numerical_atol=1e-12, numerical_rtol=1e-12,
        accepted_flags_equal=[r["accepted"] for r in ra] == [r["accepted"] for r in rb],
        raw_status_equal=[r["status"] for r in ra] == [r["status"] for r in rb],
        exogenous_arrays_equal=all(np.array_equal(a[k], b[k]) for k in
            ("samples", "theta", "weights", "sigma", "measurements", "estimates", "estimate_covariances", "obstacle_means", "obstacle_covariances", "obstacle_truth")))
    assert not comparison["within_tolerance"] and comparison["exogenous_arrays_equal"]
    write_json(output/"equivalence_failure.json", comparison)
    write_json(output/"retention_gate.json", {"passed": False, "numerical_checks_passed": False,
        "observed_mean_reduction_fraction": 1-rows[1]["mean_ms"]/rows[0]["mean_ms"],
        "completed_pairs": 1, "planned_pairs": 6, "candidate_retained": False,
        "reason": "first pair exceeds predeclared tolerance; remaining pairs/profile stopped; runtime source restored"})
    write_json(output/"candidate_algebra_replay.json", algebra(output))
    with (output/"performance_comparison.csv").open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    write_json(output/"performance_comparison.json", rows)
    repeats = {}
    for scene in ("crossing", "moving_ahead"):
        pre, _, _ = read_case(output/"prechange"/scene/"baseline")
        profiled, _, _ = read_case(output/"profile_baseline"/scene/"baseline")
        repeats[scene] = differences(pre, profiled)
    write_json(output/"baseline_repeatability.json", {"note": "same original code/inputs; second run profiled; numeric check only, timing not compared", "scenes": repeats})
    for filename in ("evaluation.py", "solver.py"):
        assert (ROOT/"integration"/filename).read_bytes() == (output/"baseline_source/integration"/filename).read_bytes()
    plot(output, a, b, ra, rb)
    print(json.dumps({"timing": rows, "equivalence": comparison}, indent=2))


if __name__ == "__main__":
    summarize(ROOT/"results/performance_optimization_20261113")
