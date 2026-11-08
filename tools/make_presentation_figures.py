"""Seven Chinese presentation figures from validated artifacts and exact formulas.

No optimization, new simulation, parameter tuning or core-source writes occur.
Run from any directory: python3 tools/make_presentation_figures.py --output ...
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys
import zipfile
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
from matplotlib.lines import Line2D
from matplotlib.patches import Circle, Ellipse, FancyBboxPatch
from matplotlib.text import Text
from scipy.stats import chi2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from risk.random_loss import random_loss
from risk.adaptive_theta import adaptive_theta
from risk.spectral_risk import spectral_weights, spectral_risk

BLUE, TEAL, ORANGE, RED, PURPLE = "#1769AA", "#008F86", "#DE8A23", "#C93B43", "#7D5BA6"
INK, MUTED, GRID, PALE = "#172E45", "#647487", "#DFE6EC", "#F3F7FA"
FIGSIZE, DPI = (16, 9), 240
FONT_FILE = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")


def read_json(path):
    return json.loads((ROOT/path).read_text(encoding="utf-8"))


def load(path):
    with np.load(ROOT/path) as data:
        return {key: data[key] for key in data}


def style():
    if not FONT_FILE.exists():
        raise FileNotFoundError("Chinese Noto CJK font is required")
    fm.fontManager.addfont(str(FONT_FILE))
    font = fm.FontProperties(fname=str(FONT_FILE)).get_name()
    plt.rcParams.update({"font.family": [font, "DejaVu Sans"], "font.size": 12,
                         "axes.titlesize": 15, "axes.labelsize": 12,
                         "axes.labelcolor": INK, "text.color": INK, "xtick.color": MUTED, "ytick.color": MUTED,
                         "axes.edgecolor": "#CBD5DE", "axes.spines.top": False, "axes.spines.right": False,
                         "axes.unicode_minus": False, "grid.color": GRID, "grid.linewidth": .7,
                         "legend.fontsize": 10, "legend.frameon": False,
                         "svg.fonttype": "path", "savefig.facecolor": "white"})


def page(number, title, subtitle, stage, footer):
    fig = plt.figure(figsize=FIGSIZE, facecolor="white")
    fig.text(.055, .944, f"{number:02d}", fontsize=24, color=TEAL, fontweight="bold", va="center")
    fig.text(.108, .944, title, fontsize=23, fontweight="bold", va="center")
    fig.text(.055, .884, subtitle, color=MUTED, fontsize=12)
    fig.text(.945, .945, stage, ha="right", va="center", fontsize=12, color=BLUE,
             bbox={"boxstyle": "round,pad=.5", "fc": PALE, "ec": "none"})
    fig.add_artist(Line2D([.055, .945], [.077, .077], transform=fig.transFigure, color=GRID, lw=1))
    fig.text(.055, .039, footer, fontsize=10, color=MUTED, va="center")
    return fig


def axis(fig, rect, xlabel=None, ylabel=None, title=None, equal=False):
    ax = fig.add_axes(rect)
    ax.set(xlabel=xlabel, ylabel=ylabel, title=title)
    ax.grid(True, alpha=.8)
    ax.set_axisbelow(True)
    if equal:
        ax.set_aspect("equal", adjustable="box")
    return ax


def card(fig, x, y, w, h, label, value, color=BLUE):
    fig.add_artist(FancyBboxPatch((x, y), w, h, transform=fig.transFigure,
                   boxstyle="round,pad=.008,rounding_size=.012", fc=PALE, ec="none", zorder=-1))
    fig.text(x+.014, y+h*.70, label, color=MUTED, fontsize=10.5, va="center")
    fig.text(x+.014, y+h*.29, value, color=color, fontsize=19, fontweight="bold", va="center")


def note(fig, x, y, lines, color=INK, fontsize=13, spacing=.055):
    for i, text in enumerate(lines):
        fig.text(x, y-i*spacing, text, fontsize=fontsize, color=color, va="top")


def heading(ax, state, color=BLUE, length=.32):
    position = state[:2]
    end = position+length*np.array([np.cos(state[2]), np.sin(state[2])])
    ax.annotate("", xy=end, xytext=position,
                arrowprops={"arrowstyle": "-|>", "color": color, "lw": 1.5, "mutation_scale": 13})


def ellipse(ax, mean, covariance, probability, color=TEAL, alpha=.12):
    eigenvalues, vectors = np.linalg.eigh(covariance)
    assert eigenvalues[0] >= -1e-12
    order = np.argsort(eigenvalues)[::-1]
    eigenvalues, vectors = np.maximum(eigenvalues[order], 0), vectors[:, order]
    radius = np.sqrt(chi2.ppf(probability, 2)*eigenvalues)
    angle = np.degrees(np.arctan2(vectors[1, 0], vectors[0, 0]))
    patch = Ellipse(mean, 2*radius[0], 2*radius[1], angle=angle,
                    facecolor=color, edgecolor=color, alpha=alpha, lw=1.4)
    ax.add_patch(patch)
    return {"probability": probability, "center": np.asarray(mean).tolist(),
            "semiaxes_m": radius.tolist(), "angle_degrees": float(angle)}


def save(fig, output, stem, metadata):
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    outside = []
    # Matplotlib retains Text objects for auto-locator ticks just outside view
    # limits, although Axis.draw does not render those ticks. Audit drawn text.
    unrendered_ticks = set()
    for ax in fig.axes:
        for coordinate_axis in (ax.xaxis, ax.yaxis):
            lo, hi = sorted(coordinate_axis.get_view_interval())
            for tick in coordinate_axis.get_major_ticks()+coordinate_axis.get_minor_ticks():
                if tick.get_loc() < lo-1e-10 or tick.get_loc() > hi+1e-10:
                    unrendered_ticks.update((tick.label1, tick.label2))
    for text in fig.findobj(match=Text):
        if text in unrendered_ticks or not text.get_visible() or not text.get_text().strip():
            continue
        box = text.get_window_extent(renderer).transformed(fig.transFigure.inverted())
        if box.x0 < -.002 or box.x1 > 1.002 or box.y0 < -.002 or box.y1 > 1.002:
            outside.append(text.get_text())
    if outside:
        raise AssertionError(f"text outside canvas: {stem}: {outside}")
    fig.savefig(output/f"{stem}.png", dpi=DPI)
    fig.savefig(output/f"{stem}.svg")
    plt.close(fig)
    return {"file": stem, "png_pixels": [3840, 2160], "text_inside_canvas": True, **metadata}


def csv_array(output, name, values, header):
    np.savetxt(output/"data"/name, values, delimiter=",", header=header, comments="", fmt="%.12g")


def fig1(output):
    source = "results/stage1_validated/default"
    d, s = load(f"{source}/trajectory.npz"), read_json(f"{source}/summary.json")
    states, predictions, dt = d["states"], d["predictions"], float(d["dt"])
    assert s["reached"] and abs(np.linalg.norm(states[-1, :2]-d["goal"])-s["final_distance"]) < 1e-12
    fig = page(1, "普通 MPC：滚动优化驱动机器人到达目标", "真实仿真记录 · Unicycle [x, y, ψ, v] · 每周期预测 20 步，仅执行首步控制", "STAGE 1",
               "数据：Stage 1 已验收默认场景。无障碍物；未添加 Terminal Cost。到达条件同时检查位置和速度。")
    ax = axis(fig, [.065, .19, .60, .61], "x (m)", "y (m)", equal=True)
    ax.plot(*states[:, :2].T, color=BLUE, lw=3.3, label="实际运动轨迹", zorder=3)
    selected = [10, 30, 50]
    for k, color in zip(selected, (TEAL, ORANGE, PURPLE)):
        ax.plot(*predictions[k, :, :2].T, "--", color=color, lw=2.3, zorder=4, label=f"t = {k*dt:.1f} s 的 MPC 预测")
        ax.scatter(*states[k, :2], s=38, color=color, zorder=6)
        heading(ax, states[k], color)
    ax.scatter(*states[0, :2], color=INK, s=65, label="起点", zorder=6)
    ax.scatter(*d["goal"], marker="*", color=ORANGE, edgecolor="white", s=240, label="目标", zorder=7)
    ax.add_patch(Circle(d["goal"], .1, fill=False, color=ORANGE, ls=":", lw=1.4))
    ax.set(xlim=(-.35, 5.65), ylim=(-.4, 3.65))
    ax.legend(loc="upper left", fontsize=10)
    card(fig, .735, .65, .205, .12, "到达时间", f"{s['simulation_seconds']:.1f} s")
    card(fig, .735, .49, .205, .12, "最终位置误差", f"{s['final_distance']:.4f} m", TEAL)
    card(fig, .735, .33, .205, .12, "最终速度", f"{s['final_speed']:.4f} m/s", TEAL)
    note(fig, .735, .23, ["实线：已经执行的运动", "虚线：当时预测的未来轨迹"], fontsize=11, spacing=.04)
    csv_array(output, "01_robot_trajectory.csv", np.column_stack([np.arange(len(states))*dt, states]), "time_s,x_m,y_m,psi_rad,v_m_s")
    return save(fig, output, "01_goal_oriented_mpc", {"sources": [f"{source}/trajectory.npz", f"{source}/summary.json"], "representative_times_s": [k*dt for k in selected], "metrics": s})


def fig2(output):
    source = "results/stage2_validated/default"
    d, s = load(f"{source}/prediction_data.npz"), read_json(f"{source}/summary.json")
    index, steps, probability = 100, [1, 5, 10, 15, 20], .95
    fig = page(2, "Kalman Filter：状态估计与未来位置不确定性", "位置观测输入 → 四维联合状态估计 → 未来 2 s 预测；速度由观测序列估计得到", "STAGE 2",
               "95% 椭圆为二维 Gaussian 模型位置区域；真实未来仅用于离线核验。RMSE 沿用原 3 s 预热口径。")
    ax = axis(fig, [.065, .285, .43, .49], "x (m)", "y (m)", "真实轨迹、带噪观测与滤波估计", equal=True)
    ax.scatter(*d["measurements"].T, s=14, color="#A7B2BD", alpha=.55, label="带噪位置观测")
    ax.plot(*d["truth"][:, :2].T, "--", color=INK, lw=1.8, label="真实轨迹")
    ax.plot(*d["estimates"][:, :2].T, color=BLUE, lw=2, label="KF 估计轨迹")
    ax.scatter(*d["estimates"][index, :2], color=ORANGE, marker="s", s=55, zorder=5, label="预测起点 t = 10 s")
    ax.legend(loc="upper right", fontsize=9)
    ax2 = axis(fig, [.565, .285, .38, .49], "x (m)", "y (m)", "t = 10 s：未来均值与 95% 位置区域", equal=True)
    past = slice(index-19, index+1)
    ax2.scatter(*d["measurements"][past].T, color="#A7B2BD", s=26, alpha=.55)
    ax2.plot(*d["truth"][past, :2].T, "--", color=INK, lw=1.7)
    ax2.plot(*d["estimates"][past, :2].T, color=BLUE, lw=2)
    lead = np.arange(1, 21)*.1
    truth = d["truth"][index, :2]+lead[:, None]*d["truth"][index, 2:]
    ax2.plot(*truth.T, ":", color=INK, lw=1.7, label="真实未来（离线）")
    ax2.plot(*np.vstack([d["estimates"][index, :2], d["mean_positions"][index]]).T, "o--", color=ORANGE, ms=3.5, lw=1.6, label="预测位置均值")
    ellipses = []
    for step in steps:
        ellipses.append(ellipse(ax2, d["mean_positions"][index, step-1], d["cov_positions"][index, step-1], probability))
        if step in (5, 10, 20):
            ax2.annotate(f"+{step*.1:.1f}s", d["mean_positions"][index, step-1], xytext=(3, 15), textcoords="offset points", fontsize=9, color=ORANGE)
    ax2.legend(handles=[Line2D([], [], color=ORANGE, ls="--", label="预测位置均值"),
                        Line2D([], [], color=INK, ls=":", label="真实未来（仅离线核验）"),
                        Line2D([], [], color=TEAL, lw=6, alpha=.3, label="95% Gaussian 位置区域")], loc="upper right", fontsize=9)
    ax2.relim(); ax2.autoscale_view(); ax2.margins(.18)
    card(fig, .065, .12, .267, .105, "位置观测 RMSE", f"{s['measurement_position_rmse']:.4f} m", MUTED)
    card(fig, .371, .12, .267, .105, "KF 位置 RMSE", f"{s['estimated_position_rmse']:.4f} m", BLUE)
    card(fig, .677, .12, .267, .105, "KF 速度 RMSE", f"{s['estimated_velocity_rmse']:.4f} m/s", TEAL)
    csv_array(output, "02_kf_estimation.csv", np.column_stack([d["times"], d["truth"], d["measurements"], d["estimates"]]), "time_s,true_x,true_y,true_vx,true_vy,measured_x,measured_y,estimated_x,estimated_y,estimated_vx,estimated_vy")
    csv_array(output, "02_prediction_snapshot.csv", np.column_stack([lead, d["mean_states"][index], d["cov_positions"][index].reshape(20, 4)]), "lead_s,mean_x,mean_y,mean_vx,mean_vy,cov_xx,cov_xy,cov_yx,cov_yy")
    return save(fig, output, "02_kalman_prediction", {"sources": [f"{source}/prediction_data.npz", f"{source}/summary.json"], "snapshot_time_s": 10., "position_ellipse_probability": probability, "ellipses": ellipses})


def fig3(output):
    cfg = read_json("results/stage3_validated/config_snapshot.json")
    p = cfg["loss"]
    distance = np.linspace(0, 2.5, 501)
    positions = np.column_stack([distance+p["robot_radius"]+p["obstacle_radius"], np.zeros_like(distance)])
    speeds = [0., .5, 1., 2.]
    curves = np.array([random_loss([0, 0], [0, 0], positions, np.tile([-c, 0], (len(distance), 1)), **p) for c in speeds])
    assert np.all(np.diff(curves, axis=1) <= 1e-12) and np.all(np.diff(curves, axis=0) >= -1e-12)
    assert curves.min() >= 0 and curves.max() <= 1+p["kappa"]
    fig = page(3, "Random Loss：距离与相对接近速度共同影响损失", "调用原 Random Loss 函数，固定其余参数；横轴为两实体的表面间距 d", "STAGE 3",
               "机制曲线由既定公式计算，非新增闭环实验。c 为径向接近速度；Loss 是规划损失，不是碰撞概率。")
    ax = axis(fig, [.075, .20, .585, .60], "表面间距 d (m)", "Random Loss  L")
    for c, y, color in zip(speeds, curves, (BLUE, TEAL, ORANGE, RED)):
        ax.plot(distance, y, lw=2.7, color=color, label=f"接近速度 c = {c:g} m/s")
    ax.axvline(p["d_safe"], ls=":", color=MUTED, lw=1.3)
    ax.text(p["d_safe"]+.025, .10, "d_s = 0.5 m", color=MUTED, fontsize=11)
    ax.set(xlim=(0, 2.5), ylim=(0, 1.85))
    ax.legend(loc="upper right")
    note(fig, .72, .75, ["距离越近，损失越高", "同一距离下，接近越快", "损失放大越明显"], fontsize=16, spacing=.06)
    note(fig, .72, .48, [r"$L=L_p(d)\,[1+\kappa\,c^2/(c^2+v_{ref}^2)]$", "κ = 1；v_ref = 1 m/s", "d_s = 0.5 m；h = 0.2 m", "c = 0 时仅保留距离损失"], fontsize=12, spacing=.065)
    csv_array(output, "03_random_loss.csv", np.column_stack([distance, curves.T]), "surface_gap_m,loss_c0,loss_c0p5,loss_c1,loss_c2")
    return save(fig, output, "03_random_loss", {"sources": ["risk/random_loss.py", "results/stage3_validated/config_snapshot.json"], "closing_speeds_m_s": speeds, "loss_parameters": p, "numerical_checks": {"distance_decreases_loss": True, "closing_speed_increases_loss": True, "bounded": True}})


def fig4(output):
    cfg = read_json("results/stage3_validated/config_snapshot.json")["adaptive"]
    sigma = np.linspace(0, .8, 401)
    theta = adaptive_theta(sigma, **cfg)
    assert adaptive_theta([.2], **cfg)[0] == 2 and np.all(theta[sigma >= .5] == 5)
    fig = page(4, "Adaptive θ：由预测不确定性调整尾部风险偏好", "σ 为位置协方差最大特征值的平方根；θ 采用任务书规定的线性增长与上限饱和", "STAGE 3",
               "映射仅依赖预测不确定性。该图验证计算机制；闭环对照尚未证明自适应 θ 优于固定 θ。")
    ax = axis(fig, [.075, .20, .585, .60], "预测不确定性 σ (m)", "风险厌恶参数 θ")
    ax.axvspan(.5, .8, color=PALE, zorder=-2)
    ax.plot(sigma, theta, color=BLUE, lw=3.4)
    ax.axvline(.5, color=ORANGE, ls=":", lw=1.5)
    ax.plot([0, .2, .2], [2, 2, 0], "--", color=TEAL, lw=1.2)
    ax.scatter([.2, .5], [2, 5], color=[TEAL, ORANGE], s=70, zorder=5)
    ax.annotate("σ = 0.2 m → θ = 2", xy=(.2, 2), xytext=(.28, 1.4), arrowprops={"arrowstyle": "-", "color": TEAL}, color=TEAL, fontsize=12)
    ax.text(.62, 4.5, "达到上限后饱和", color=MUTED, fontsize=12, ha="center")
    ax.set(xlim=(0, .8), ylim=(0, 5.6))
    note(fig, .72, .74, ["原始参数", "θ_min = 0", "θ_max = 5", "σ_ref = 0.5 m"], fontsize=15, spacing=.065)
    note(fig, .72, .40, [r"$\theta=5\,\min(\sigma/0.5,\,1)$", "σ 增大时，提高高损失", "分位数在 SRM 中的权重"], fontsize=13, spacing=.065)
    csv_array(output, "04_adaptive_theta.csv", np.column_stack([sigma, theta]), "sigma_m,theta")
    return save(fig, output, "04_adaptive_theta", {"sources": ["risk/adaptive_theta.py", "results/stage3_validated/config_snapshot.json"], "parameters": cfg, "example_sigma_m": .2, "example_theta": 2.})


def fig5(output):
    d = load("results/stage3_validated/risk_data.npz")
    losses = d["fixture_losses"]
    assert np.array_equal(losses, [0, .1, .3, 1.])
    m = 64
    w0, w5 = spectral_weights(0, m), spectral_weights(5, m)
    a0, a5 = spectral_weights(0, 4), spectral_weights(5, 4)
    rho0, rho5 = spectral_risk(losses, a0), spectral_risk(losses, a5)
    assert abs(rho0-.35) < 1e-12 and abs(rho5-.7859737171362242) < 1e-12
    fig = page(5, "Spectral Risk：提高高损失分位数的评价权重", "同一损失分布下比较 θ = 0 与 θ = 5；先升序排序，再按分位数加权", "STAGE 3",
               "谱权重用于评价损失分位数，不是状态样本发生概率；图中上尾权重随分位数增大。")
    ax = axis(fig, [.07, .30, .40, .46], r"损失分位数 $m/M$", r"离散谱权重 $w_m$", "M = 64：谱权重分配")
    quantiles = np.arange(1, m+1)/m
    ax.axvspan(.75, 1, color=ORANGE, alpha=.09)
    ax.plot(quantiles, w0, color=BLUE, lw=2.6, label="θ = 0：均匀权重")
    ax.plot(quantiles, w5, color=ORANGE, lw=2.8, label="θ = 5：强调高损失尾部")
    ax.text(.875, .076, "高损失尾部", color=ORANGE, ha="center", fontsize=10)
    ax.set(xlim=(0, 1), ylim=(0, .085))
    ax.legend(loc="upper left", fontsize=10)
    ax2 = axis(fig, [.57, .30, .365, .46], r"升序排列的损失样本 $L_{(m)}$", "对应谱权重", "同一四损失样例：[0, 0.1, 0.3, 1.0]")
    x = np.arange(4)
    ax2.bar(x-.17, a0, width=.32, color=BLUE, label="θ = 0")
    ax2.bar(x+.17, a5, width=.32, color=ORANGE, label="θ = 5")
    ax2.set_xticks(x, ["0", "0.1", "0.3", "1.0"])
    ax2.set_ylim(0, .85)
    ax2.legend(loc="upper left")
    for xx, yy in zip(x+.17, a5):
        ax2.text(xx, yy+.02, f"{yy:.3f}", ha="center", fontsize=10, color=ORANGE)
    card(fig, .07, .12, .265, .11, "θ = 0：期望损失", f"SRM = {rho0:.3f}", BLUE)
    card(fig, .375, .12, .265, .11, "θ = 5：尾部风险评价", f"SRM = {rho5:.3f}", ORANGE)
    card(fig, .68, .12, .265, .11, "最后 25% 分位的累计权重（M=64）", f"25.0% → {w5[-16:].sum()*100:.1f}%", TEAL)
    csv_array(output, "05_spectral_weights_M64.csv", np.column_stack([quantiles, w0, w5]), "quantile_upper,weight_theta0,weight_theta5")
    csv_array(output, "05_four_loss_fixture.csv", np.column_stack([losses, a0, a5, losses*a0, losses*a5]), "sorted_loss,weight_theta0,weight_theta5,contribution_theta0,contribution_theta5")
    return save(fig, output, "05_spectral_risk", {"sources": ["risk/spectral_risk.py", "results/stage3_validated/risk_data.npz"], "rho_theta0": rho0, "rho_theta5": rho5, "tail_quartile_weight_theta5_M64": float(w5[-16:].sum())})


def fig6(output):
    source = "results/final_acceptance_20261102/comparisons/crossing/full"
    d, s, cfg = load(f"{source}/closed_loop.npz"), read_json(f"{source}/summary.json"), read_json(f"{source}/config_snapshot.json")
    assert s["reached"] and not s["collision"]
    k, dt = 30, float(d["dt"])
    probability = 1-cfg["safety"]["delta"]
    fig = page(6, "完整 SA-SRM-MPC：预测、风险与控制形成闭环", "单动态障碍物横穿 · 位置观测 → KF → SRM → 约束 MPC → 执行首步控制", "STAGE 4",
               "90% 为控制配置 δ=0.1 对应的 Gaussian 位置区域，仅表示预测不确定性；本实例无碰撞不构成严格安全保证。")
    ax = axis(fig, [.06, .285, .43, .49], "x (m)", "y (m)", "完整执行轨迹：机器人与动态障碍物", equal=True)
    ax.plot(*d["states"][:, :2].T, color=BLUE, lw=3, label="机器人实际轨迹")
    ax.plot(*d["obstacle_truth"][:, 0, :2].T, "--", color=ORANGE, lw=2, label="障碍物真实轨迹")
    for index in (20, 30, 40):
        robot, obstacle = d["states"][index], d["obstacle_truth"][index, 0]
        ax.add_patch(Circle(robot[:2], cfg["loss"]["robot_radius"], fc=BLUE, ec=BLUE, alpha=.09))
        ax.add_patch(Circle(obstacle[:2], cfg["loss"]["obstacle_radius"], fc=ORANGE, ec=ORANGE, alpha=.16))
        ax.scatter(*robot[:2], color=BLUE, s=22, zorder=4)
        ax.scatter(*obstacle[:2], color=ORANGE, marker="s", s=25, zorder=4)
        heading(ax, robot, BLUE, .27)
        ax.annotate(f"{index*dt:.0f}s", robot[:2], xytext=(-22, 12), textcoords="offset points", color=BLUE, fontsize=10)
        ax.annotate(f"{index*dt:.0f}s", obstacle[:2], xytext=(9, -3), textcoords="offset points", color=ORANGE, fontsize=10)
    ax.scatter(*d["goal"], marker="*", color=ORANGE, s=180, zorder=6, label="目标")
    ax.scatter(*d["states"][0, :2], color=INK, s=36, label="起点", zorder=6)
    ax.set(xlim=(-.4, 5.5), ylim=(-2.2, 2.95))
    ax.legend(loc="upper left", fontsize=9)
    ax2 = axis(fig, [.57, .285, .375, .49], "x (m)", "y (m)", "t = 3.0 s：当周期计划与预测区域", equal=True)
    ax2.plot(*d["states"][:k+1, :2].T, color=BLUE, lw=2.5)
    ax2.plot(*d["robot_plans"][k, :, :2].T, "--", color=TEAL, lw=2, label="MPC 机器人预测轨迹")
    ax2.plot(*d["obstacle_means"][k, 0, :, :2].T, "o--", color=ORANGE, lw=1.6, ms=3, label="KF 障碍物预测均值")
    shapes = []
    for step in (1, 5, 10, 15, 20):
        shapes.append(ellipse(ax2, d["obstacle_means"][k, 0, step-1, :2], d["obstacle_covariances"][k, 0, step-1, :2, :2], probability, TEAL, .18))
    ax2.add_patch(Circle(d["states"][k, :2], cfg["loss"]["robot_radius"], fc=BLUE, ec=BLUE, alpha=.12))
    ax2.add_patch(Circle(d["obstacle_truth"][k, 0, :2], cfg["loss"]["obstacle_radius"], fc=ORANGE, ec=ORANGE, alpha=.15))
    ax2.scatter(*d["states"][k, :2], s=40, color=BLUE, zorder=6)
    heading(ax2, d["states"][k], BLUE)
    ax2.set(xlim=(1.4, 4.55), ylim=(-.55, 1.75))
    ax2.legend(handles=[Line2D([], [], color=TEAL, ls="--", label="机器人预测轨迹"),
                        Line2D([], [], color=ORANGE, ls="--", label="障碍物预测均值"),
                        Line2D([], [], color=TEAL, lw=6, alpha=.3, label="90% 位置区域")], loc="lower right", fontsize=9)
    card(fig, .065, .12, .267, .105, "避障后到达目标", f"{s['simulation_seconds']:.1f} s", BLUE)
    card(fig, .371, .12, .267, .105, "最小实际表面间距", f"{s['minimum_realized_surface_gap']:.4f} m", TEAL)
    card(fig, .677, .12, .267, .105, "实际碰撞", "0 次", TEAL)
    csv_array(output, "06_closed_loop_trajectory.csv", np.column_stack([np.arange(len(d["states"]))*dt, d["states"], d["obstacle_truth"][:, 0]]), "time_s,robot_x,robot_y,robot_psi,robot_v,obstacle_x,obstacle_y,obstacle_vx,obstacle_vy")
    return save(fig, output, "06_sa_srm_mpc_navigation", {"sources": [f"{source}/closed_loop.npz", f"{source}/summary.json", f"{source}/config_snapshot.json"], "snapshot_time_s": k*dt, "position_ellipse_probability": probability, "ellipses": shapes, "metrics": s})


def fig7(output):
    names = ["crossing_repeat", "crossing_seed17", "crossing_seed42", "moving_ahead_seed17", "moving_ahead_seed42"]
    labels = ["横穿·原种子", "横穿·种子17", "横穿·种子42", "同向·种子17", "同向·种子42"]
    colors = [BLUE, TEAL, PURPLE, ORANGE, "#679356"]
    groups = [read_json(f"results/stage5_validation/{name}/records.json") for name in names]
    records = [r for group in groups for r in group]
    ms = np.array([r["solve_seconds"]*1000 for r in records])
    raw_fail = np.array([not r["solver_success"] for r in records])
    guard = np.array([r["solver_success"] and not r["accepted"] for r in records])
    over = ms > 100
    assert len(ms) == 487 and over.sum() == 11 and raw_fail.sum() == 8 and guard.sum() == 1
    fig = page(7, "MPC 求解时间与稳定性：明确当前实时性边界", "Stage 5 的 5 次已验收闭环运行 · 逐控制周期历史耗时重绘，未重新计时", "STAGE 5",
               "计时含风险上下文准备、SLSQP 与解检查，不含输出/绘图。487 周期中 11 次超过 100 ms，尚无硬实时保证。")
    ax = axis(fig, [.07, .33, .865, .44], "控制周期（按 5 次运行顺序拼接）", "求解耗时 (ms)")
    start = 0
    for i, (name, group, label, color) in enumerate(zip(names, groups, labels, colors)):
        indices = np.arange(start, start+len(group))
        ax.plot(indices, ms[indices], color=color, lw=1.3)
        if i % 2 == 0:
            ax.axvspan(start, start+len(group)-1, color=PALE, zorder=-2)
        if start:
            ax.axvline(start-.5, lw=.7, color=GRID)
        ax.text(indices.mean(), 147, label, color=color, ha="center", fontsize=10)
        start += len(group)
    ax.axhline(100, color=RED, ls="--", lw=1.5, label="100 ms 参考线")
    idx = np.arange(len(ms))
    ax.scatter(idx[over], ms[over], facecolors="none", edgecolors=RED, s=45, lw=1.2, zorder=5, label="超过 100 ms")
    ax.scatter(idx[raw_fail], ms[raw_fail], color=RED, marker="x", s=48, lw=1.8, zorder=6, label="求解失败 → 制动回退")
    ax.scatter(idx[guard], ms[guard], color=ORANGE, marker="D", s=40, zorder=6, label="成功解被保护拒绝")
    ax.set(xlim=(-3, len(ms)+2), ylim=(0, 156))
    ax.legend(loc="upper left", bbox_to_anchor=(0, -.135), ncol=4, fontsize=9.5)
    for x, label, value, color in [(.07, "记录周期", "487", BLUE), (.247, "合并求解均值", f"{ms.mean():.2f} ms", BLUE),
                                  (.424, "合并求解 P95", f"{np.percentile(ms,95):.2f} ms", TEAL),
                                  (.601, "超过 100 ms", "11 / 487", RED), (.778, "回退：8 次失败 + 1 次保护", "9 次", ORANGE)]:
        card(fig, x, .12, .157, .105, label, value, color)
    with (output/"data/07_solver_times.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["scenario", "global_cycle", "local_cycle", "solve_ms", "solver_success", "accepted", "fallback_reason", "over_100ms"])
        index = 0
        for name, group in zip(names, groups):
            for r in group:
                writer.writerow([name, index, r["step"], r["solve_seconds"]*1000, r["solver_success"], r["accepted"], r["fallback_reason"], ms[index]>100])
                index += 1
    return save(fig, output, "07_solver_time_stability", {"sources": [f"results/stage5_validation/{name}/records.json" for name in names], "cycles": len(ms), "pooled_mean_ms": float(ms.mean()), "pooled_p95_ms": float(np.percentile(ms,95)), "maximum_ms": float(ms.max()), "over_100ms": int(over.sum()), "raw_solver_failures": int(raw_fail.sum()), "guard_rejections": int(guard.sum()), "fallback_count": int(raw_fail.sum()+guard.sum())})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--overwrite", action="store_true", help="regenerate this tool's seven figure files")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if any(output.glob("0[1-7]_*.png")) and not args.overwrite:
        parser.error("figures already exist; use a new output directory")
    (output/"data").mkdir(exist_ok=True)
    style()
    figures = []
    for draw in (fig1, fig2, fig3, fig4, fig5, fig6, fig7):
        figures.append(draw(output))
        print(f"saved {figures[-1]['file']}", flush=True)
    inputs = sorted({source for item in figures for source in item["sources"]})
    metadata = {"date": "2026-11-03", "purpose": "seven presentation figures; exact formulas and archived measurements",
                "figures": figures, "input_sha256": {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in inputs},
                "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(), "font_file": str(FONT_FILE),
                "note": "no new simulations, timing runs, optimization or parameter tuning"}
    (output/"figure_metadata.json").write_text(json.dumps(metadata, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    # A contact sheet of the seven scientific figures; the original attachment
    # is used only as a list of requested figure types, never as plot data.
    from PIL import Image
    preview, axes = plt.subplots(4, 2, figsize=(16, 18), facecolor=PALE)
    for ax, item in zip(axes.ravel(), figures):
        ax.imshow(Image.open(output/f"{item['file']}.png"))
        ax.axis("off")
    axes[-1, -1].axis("off")
    axes[-1, -1].text(.08, .68, "SA-SRM-MPC\n七张展示图", fontsize=26, color=INK, weight="bold", transform=axes[-1, -1].transAxes)
    axes[-1, -1].text(.08, .30, "PNG · 3840 × 2160\nSVG · 矢量图\n真实记录 / 既定公式 / 中文标注", fontsize=15, color=MUTED, linespacing=1.7, transform=axes[-1, -1].transAxes)
    preview.subplots_adjust(left=.01, right=.99, bottom=.01, top=.99, hspace=.015, wspace=.015)
    preview.savefig(output/"00_preview.png", dpi=100)
    plt.close(preview)
    print("all seven figures and preview saved", flush=True)


if __name__ == "__main__":
    main()
