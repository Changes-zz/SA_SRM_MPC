"""One additive presentation figure; only read existing controlled-run data."""
import argparse
from copy import deepcopy
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from make_presentation_figures import ROOT, BLUE, ORANGE, INK, MUTED, GRID, PALE, style, page, axis, save


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    stem = "08_full_vs_no_risk_trajectory_controls"
    if (out/f"{stem}.png").exists():
        parser.error("figure already exists; use a new directory")
    base = ROOT/"results/final_acceptance_20261102/comparisons/moving_ahead"
    data, configs, metrics = {}, {}, {}
    sources = []
    for name in ("full", "lambda_zero"):
        directory = base/name
        with np.load(directory/"closed_loop.npz") as saved:
            data[name] = {key: saved[key] for key in saved}
        configs[name] = json.loads((directory/"config_snapshot.json").read_text())
        metrics[name] = json.loads((directory/"metrics.json").read_text())
        sources.extend(directory/file for file in ("closed_loop.npz", "config_snapshot.json", "metrics.json"))
        d, cfg, m = data[name], configs[name], metrics[name]
        assert m["reached"] and not m["collision"]
        path = np.linalg.norm(np.diff(d["states"][:, :2], axis=0), axis=1).sum()
        delta = np.diff(np.vstack([cfg["base"]["simulation"]["previous_control"], d["controls"]]), axis=0)
        np.testing.assert_allclose(path, m["path_length_m"], atol=1e-12)
        np.testing.assert_allclose(np.abs(delta).sum(axis=0), [m["acceleration_total_variation"], m["yaw_rate_total_variation"]], atol=1e-12)
        np.testing.assert_allclose(len(d["controls"])*float(d["dt"]), m["arrival_seconds"], atol=1e-12)
    expected = deepcopy(configs["full"])
    expected["risk"]["weight"] = 0.
    assert expected == configs["lambda_zero"], "comparison changed other configuration fields"
    common = min(len(d["controls"]) for d in data.values())
    for key in ("measurements", "estimates", "estimate_covariances", "obstacle_means", "obstacle_covariances", "samples", "sigma", "theta", "weights"):
        np.testing.assert_array_equal(data["full"][key][:common], data["lambda_zero"][key][:common])
    np.testing.assert_array_equal(data["full"]["obstacle_truth"][:common+1], data["lambda_zero"]["obstacle_truth"][:common+1])
    np.testing.assert_array_equal(data["full"]["states"][0], data["lambda_zero"]["states"][0])
    style()
    fig = page(8, "完整算法与关闭风险代价：轨迹及控制对比",
               "前方同向障碍物 · 完整组 λ_R = 2，关闭风险组 λ_R = 0 · 相同场景、随机种子、观测噪声与安全约束",
               "机制对照",
               "本例完整组控制变化较小，但路径更长、到达更慢；两组均无碰撞并存在绕圈。TV 含初始输入，曲线到达后结束、不补零。")
    fig.legend(handles=[Line2D([], [], color=BLUE, lw=2.7, label="完整 SA-SRM-MPC（λ_R = 2）"),
                        Line2D([], [], color=ORANGE, lw=2.7, label="关闭风险代价（λ_R = 0）"),
                        Line2D([], [], color=MUTED, ls="--", label="障碍物真值轨迹（0–6 s）"),
                        Line2D([], [], color=INK, marker="*", ls="none", ms=11, label="目标")],
               loc="center", bbox_to_anchor=(.50, .845), ncol=4, fontsize=10.5)
    xy = axis(fig, [.065, .37, .43, .41], "x (m)", "y (m)", "实际运动轨迹（保留完整绕圈段）", equal=True)
    acceleration = axis(fig, [.58, .605, .365, .175], ylabel="a (m/s²)", title="加速度输入")
    yaw = axis(fig, [.58, .37, .365, .175], "仿真时间 (s)", "ω (rad/s)", "角速度输入")
    for name, color in (("full", BLUE), ("lambda_zero", ORANGE)):
        d, m = data[name], metrics[name]
        dt = float(d["dt"])
        xy.plot(*d["states"][:, :2].T, color=color, lw=2.7)
        edges = np.arange(len(d["controls"])+1)*dt
        for ax, column in ((acceleration, 0), (yaw, 1)):
            # Controls are held on [k*dt,(k+1)*dt); stop at that run's arrival.
            values = np.r_[d["controls"][:, column], d["controls"][-1, column]]
            ax.step(edges, values, where="post", color=color, lw=1.5, alpha=.95)
            ax.axvline(m["arrival_seconds"], color=color, ls=":", lw=.9, alpha=.7)
    truth = data["full"]["obstacle_truth"][:61, 0, :2]
    xy.plot(*truth.T, "--", color=MUTED, lw=1.5)
    xy.annotate("", xy=truth[-1], xytext=truth[-6], arrowprops={"arrowstyle": "-|>", "color": MUTED, "lw": 1.5})
    xy.text(3.25, .12, "障碍物：0.4 m/s →", color=MUTED, fontsize=10, ha="center")
    xy.scatter(*data["full"]["states"][0, :2], color=INK, s=35, zorder=5)
    xy.annotate("起点", data["full"]["states"][0, :2], xytext=(0, 10), textcoords="offset points", fontsize=10)
    xy.scatter(*data["full"]["goal"], color=INK, marker="*", s=150, zorder=6)
    xy.set(xlim=(-.25, 6.2), ylim=(-1.05, 1.32))
    for ax, bound in ((acceleration, 1.), (yaw, 1.5)):
        ax.set_xlim(0, 13.6)
        ax.set_ylim(-1.14*bound, 1.14*bound)
        ax.axhline(bound, ls=":", color=MUTED, lw=.7, alpha=.55)
        ax.axhline(-bound, ls=":", color=MUTED, lw=.7, alpha=.55)
        ax.tick_params(labelsize=10)
    acceleration.tick_params(labelbottom=False)
    table_ax = fig.add_axes([.065, .115, .88, .16])
    table_ax.axis("off")
    rows = []
    for name, label in (("full", "完整算法  λ_R=2"), ("lambda_zero", "关闭风险  λ_R=0")):
        m = metrics[name]
        rows.append([label, f"{m['arrival_seconds']:.1f}", f"{m['path_length_m']:.3f}",
                     f"{m['minimum_realized_surface_gap']:.4f}", f"{m['acceleration_total_variation']:.3f}", f"{m['yaw_rate_total_variation']:.3f}"])
    table = table_ax.table(cellText=rows,
                          colLabels=["方案", "到达时间 (s)", "路径长度 (m)", "最小表面间距 (m)", "TV(a) (m/s²)", "TV(ω) (rad/s)"],
                          colWidths=[.24, .14, .15, .18, .145, .145], cellLoc="center", bbox=[0, 0, 1, 1])
    table.auto_set_font_size(False)
    table.set_fontsize(11)
    for (row, column), cell in table.get_celld().items():
        cell.set_edgecolor(GRID)
        cell.set_linewidth(.65)
        cell.set_facecolor(PALE if row == 0 else "white")
        cell.get_text().set_color(INK if row == 0 else BLUE if row == 1 else ORANGE)
        if row == 0 or column == 0:
            cell.get_text().set_weight("bold")
    metadata = save(fig, out, stem, {"scenario": "moving_ahead", "source": str(base.relative_to(ROOT)),
                    "common_prefix_cycles": common, "fairness_exact": True,
                    "config_changed_paths": ["risk.weight"], "metrics": metrics,
                    "control_plot": "zero-order hold, natural end at each run arrival; no smoothing or padding",
                    "obstacle_track_display": "true motion from 0 to 6 seconds; robot tracks shown in full"})
    metadata["source_sha256"] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources}
    metadata["plot_script_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    helper = Path(__file__).with_name("make_presentation_figures.py")
    metadata["style_helper_sha256"] = hashlib.sha256(helper.read_bytes()).hexdigest()
    (out/"figure_metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")
    with (out/"trajectory_controls.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["variant", "time_s", "robot_x", "robot_y", "psi_rad", "v_m_s", "a_m_s2", "omega_rad_s"])
        for name, d in data.items():
            for k, control in enumerate(d["controls"]):
                writer.writerow([name, k*float(d["dt"]), *d["states"][k], *control])
    print(json.dumps({"saved": stem, "fairness_exact_common_cycles": common, "numerical_metrics_checked": True}, ensure_ascii=False))


if __name__ == "__main__":
    main()
