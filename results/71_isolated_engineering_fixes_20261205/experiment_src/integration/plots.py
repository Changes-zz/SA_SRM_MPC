"""Closed-loop animation and numeric plots, reusing Stage 1's unchanged view."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from visualization.plots import Viewer
from visualization.prediction_plots import add_position_ellipse


def save_plots(run, config, output, animate=False):
    output = Path(output)
    data, records = run.arrays, run.records
    base = config["base"]
    viewer = Viewer(data["states"], data["goal"], base)
    no, steps = data["obstacle_truth"].shape[1], len(data["controls"])
    lines, predictions, dots, circles = [], [], [], []
    for j in range(no):
        line, = viewer.ax.plot([], [], color=f"C{j+3}", alpha=.6, label=f"Obstacle {j+1} truth")
        prediction, = viewer.ax.plot([], [], "--", color=f"C{j+3}", lw=1.5, label=f"Obstacle {j+1} KF forecast")
        dot, = viewer.ax.plot([], [], "o", color=f"C{j+3}")
        circle = plt.Circle((0, 0), config["loss"]["obstacle_radius"], color=f"C{j+3}", alpha=.18)
        viewer.ax.add_patch(circle)
        lines.append(line)
        predictions.append(prediction)
        dots.append(dot)
        circles.append(circle)
    robot_circle = plt.Circle((0, 0), config["loss"]["robot_radius"], color="C0", alpha=.15)
    viewer.ax.add_patch(robot_circle)
    ellipses = []
    points = np.vstack([data["states"][:, :2], data["goal"][None], data["obstacle_truth"][..., :2].reshape(-1, 2)])
    margin = .7
    viewer.ax.set_xlim(points[:, 0].min()-margin, points[:, 0].max()+margin)
    viewer.ax.set_ylim(points[:, 1].min()-margin, points[:, 1].max()+margin)
    viewer.ax.legend(fontsize=7, loc="best")
    times = [r["solve_seconds"] for r in records]

    def draw(frame):
        viewer.update(data["states"], data["controls"], data["robot_plans"], times, frame)
        robot_circle.center = data["states"][frame, :2]
        viewer.ax.set_title(f"SA-SRM-MPC: t={frame*base.model['dt']:.1f} s")
        while ellipses:
            ellipses.pop().remove()
        for j in range(no):
            p = data["obstacle_truth"][:frame+1, j, :2]
            lines[j].set_data(p[:, 0], p[:, 1])
            dots[j].set_data([p[-1, 0]], [p[-1, 1]])
            circles[j].center = p[-1]
            if steps:
                k = min(frame, steps-1)
                forecast = data["obstacle_means"][k, j]
                predictions[j].set_data(forecast[:, 0], forecast[:, 1])
                for index in (0, len(forecast)-1):
                    ellipses.append(add_position_ellipse(viewer.ax, forecast[index, :2], data["obstacle_covariances"][k, j, index, :2, :2],
                                     1-config["safety"]["delta"], edgecolor=f"C{j+3}", facecolor="none", alpha=.4))
        return []

    draw(steps)
    viewer.figure.savefig(output/"navigation.png", dpi=config["visualization"]["dpi"])
    if animate and steps:
        stride = config["visualization"]["animation_stride"]
        frames = sorted(set([*range(0, steps+1, stride), steps]))
        animation = FuncAnimation(viewer.figure, draw, frames=frames, interval=stride*base.model["dt"]*1000)
        animation.save(output/"navigation.gif", writer=PillowWriter(fps=1/(stride*base.model["dt"])), dpi=90)
    plt.close(viewer.figure)
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), constrained_layout=True)
    time = np.arange(steps)*base.model["dt"]
    for key in ("goal_cost", "control_cost", "risk_cost", "slack_cost"):
        axes[0].plot(time, [r[key] for r in records], label=key)
    axes[0].set(ylabel="Cost components", yscale="symlog")
    if no and steps:
        axes[1].plot(time, data["segment_gaps"].min(axis=1), label="Realized closest surface gap (offline)")
        axes[1].plot(time, [r["max_first_step_slack"] for r in records], label="First-step slack")
        axes[1].plot(time, [r["max_slack"] for r in records], label="Maximum horizon slack")
    axes[1].axhline(0, color="black", ls=":")
    axes[1].set_ylabel("Distance / slack [m]")
    if no and steps:
        axes[2].plot(time, data["theta"].min(axis=(1, 2)), label="theta minimum")
        axes[2].plot(time, data["theta"].max(axis=(1, 2)), label="theta maximum")
    axes[2].set(xlabel="Simulation time [s]", ylabel="Adaptive theta")
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend(fontsize=8)
    fig.savefig(output/"risk_and_safety.png", dpi=config["visualization"]["dpi"])
    plt.close(fig)
