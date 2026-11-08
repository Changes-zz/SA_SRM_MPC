"""Independent checks on saved numeric artifacts; writes a comparison table."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def verify(directory):
    checks = []
    summaries = json.loads((directory / "suite_summary.json").read_text())
    for name, summary in summaries.items():
        case = directory / name
        cfg = json.loads((case / "config_snapshot.json").read_text())
        records = json.loads((case / "solver_records.json").read_text())
        with np.load(case / "trajectory.npz") as saved:
            states, controls, predictions = saved["states"], saved["controls"], saved["predictions"]
            goal, dt = saved["goal"], float(saved["dt"])
        distance = np.linalg.norm(states[-1, :2] - goal)
        assert summary["reached"], f"{name}: did not reach goal"
        assert distance <= cfg["simulation"]["position_tolerance"], name
        assert abs(states[-1, 3]) <= cfg["simulation"]["speed_tolerance"], name
        assert len(states) == len(controls) + 1 == len(records) + 1, name
        if len(controls):
            # Validate persisted physical transitions independently of rollout().
            expected = states[:-1].copy()
            expected[:, 0] += states[:-1, 3] * np.cos(states[:-1, 2]) * dt
            expected[:, 1] += states[:-1, 3] * np.sin(states[:-1, 2]) * dt
            expected[:, 2] += controls[:, 1] * dt
            expected[:, 3] += controls[:, 0] * dt
            np.testing.assert_allclose(states[1:], expected, atol=1e-12)
            np.testing.assert_allclose(predictions[:, 0], states[:-1], atol=1e-12)
            np.testing.assert_allclose(predictions[:, 1], states[1:], atol=1e-12)
            for values, bounds in [(states[:, 3], cfg["limits"]["speed"]),
                                   (predictions[:, :, 3], cfg["limits"]["speed"]),
                                   (controls[:, 0], cfg["limits"]["acceleration"]),
                                   (controls[:, 1], cfg["limits"]["yaw_rate"])]:
                assert np.isfinite(values).all(), name
                assert np.min(values) >= bounds[0] - 1e-12 and np.max(values) <= bounds[1] + 1e-12, name
            assert all(r["accepted"] and r["solver_success"] for r in records), name
            assert all(np.isfinite(r["objective"]) and r["solve_seconds"] >= 0 for r in records), name
            assert all(abs(r["objective"] - r["goal_cost"] - r["control_cost"]) < 1e-9 for r in records), name
        checks.append({"scenario": name, "passed": True, "steps": summary["steps"],
                       "distance_m": float(distance), "speed_m_s": float(states[-1, 3]),
                       "mean_solve_ms": summary["solve_mean_seconds"] * 1000,
                       "p95_solve_ms": summary["solve_p95_seconds"] * 1000,
                       "max_solve_ms": summary["solve_max_seconds"] * 1000,
                       "cycles_over_100ms": summary["cycles_exceeding_dt"],
                       "solver_failures": summary["solver_failures"]})
    with (directory / "acceptance.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(checks[0]))
        writer.writeheader()
        writer.writerows(checks)
    text = ["# Stage 1 保存数据独立核验", "", "全部场景的位置、速度、执行输入、预测速度、单步动力学和求解记录核验通过。", "",
            "| 场景 | 步数 | 末距离 m | 末速度 m/s | 求解均值 ms | P95 ms | 最大 ms | 超过100ms周期 |", "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for row in checks:
        text.append(f"| {row['scenario']} | {row['steps']} | {row['distance_m']:.5f} | {row['speed_m_s']:.5f} | "
                    f"{row['mean_solve_ms']:.2f} | {row['p95_solve_ms']:.2f} | {row['max_solve_ms']:.2f} | {row['cycles_over_100ms']} |")
    text.extend(["", "求解计时为当前机器上的 SLSQP 墙钟耗时，不包含可视化/文件写入，不构成硬实时保证。"])
    (directory / "acceptance.md").write_text("\n".join(text) + "\n", encoding="utf-8")
    print(f"PASS: {len(checks)} scenarios; persisted numerical data verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    verify(parser.parse_args().directory)
