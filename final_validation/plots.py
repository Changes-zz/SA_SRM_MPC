"""Static scientific comparisons; no online/controller dependencies."""
from pathlib import Path
import csv
import numpy as np
from scipy.stats import chi2


LABELS = {"full": "SA-SRM-MPC", "lambda_zero": "lambda_R = 0", "fixed_theta": "fixed theta = 2.5"}
COLORS = {"full": "#1769aa", "lambda_zero": "#d55e00", "fixed_theta": "#009e73"}


def diagnostics(run, cfg, active_tolerance):
    d, records = run.arrays, run.records
    radius = cfg["loss"]["robot_radius"]+cfg["loss"]["obstacle_radius"]
    clearance = radius+cfg["safety"]["d_min"]+np.sqrt(chi2.ppf(1-cfg["safety"]["delta"], 2))*d["sigma"]
    distances = np.linalg.norm(d["robot_plans"][:, None, 1:, :2]-d["obstacle_means"][..., :2], axis=-1)
    residual = distances-clearance+d["slack"]
    rows = []
    for k, r in enumerate(records):
        rows.append({"time_s": k*float(d["dt"]), "x_m": d["states"][k, 0], "y_m": d["states"][k, 1],
                     "speed_m_s": d["states"][k, 3], "acceleration_m_s2": d["controls"][k, 0], "yaw_rate_rad_s": d["controls"][k, 1],
                     "goal_distance_m": np.linalg.norm(d["states"][k, :2]-d["goal"]),
                     "interval_min_surface_gap_m": d["segment_gaps"][k].min(),
                     "solve_seconds": r["solve_seconds"], "accepted": r["accepted"], "solver_success": r["solver_success"],
                     "theta_min": d["theta"][k].min(), "theta_mean": d["theta"][k].mean(), "theta_max": d["theta"][k].max(),
                     "goal_cost": r["goal_cost"], "control_cost": r["control_cost"],
                     "risk_cost": r["risk_cost"], "weighted_risk_cost": cfg["risk"]["weight"]*r["risk_cost"],
                     "slack_cost": r["slack_cost"], "max_slack_m": d["slack"][k].max(),
                     "max_first_step_slack_m": d["slack"][k, :, 0].max(),
                     "active_constraint_fraction": np.mean(residual[k] <= active_tolerance)})
    return rows


def write_csv(path, rows):
    with Path(path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def comparison_figures(scene_name, runs, configs, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    output = Path(output)
    for group, control in (("A", "lambda_zero"), ("B", "fixed_theta")):
        keys = ("full", control)
        common = min(len(runs[key].arrays["controls"]) for key in keys)
        dt = float(runs["full"].arrays["dt"])
        fig, ax = plt.subplots(figsize=(8.5, 6), constrained_layout=True)
        for key in keys:
            d = runs[key].arrays
            ax.plot(d["states"][:, 0], d["states"][:, 1], color=COLORS[key], label=LABELS[key], lw=2)
            # Matched timestamps distinguish geometric crossings from collisions.
            for second in (2, 4, 6):
                k = round(second/dt)
                if k <= common:
                    ax.scatter(*d["states"][k, :2], color=COLORS[key], s=30)
                    ax.annotate(f"{second}s", d["states"][k, :2], xytext=(3, 5), textcoords="offset points", color=COLORS[key], fontsize=8)
        longest = max((runs[key].arrays for key in keys), key=lambda d: len(d["states"]))
        for j in range(longest["obstacle_truth"].shape[1]):
            truth = longest["obstacle_truth"][:, j, :2]
            ax.plot(truth[:, 0], truth[:, 1], "--", color="0.5", label="obstacle truth" if j == 0 else None)
            for second in (2, 4, 6):
                k = round(second/dt)
                if k <= common:
                    ax.scatter(*truth[k], marker="x", color="0.25")
                    ax.annotate(f"{second}s", truth[k], xytext=(3, 5), textcoords="offset points", fontsize=8)
        ax.scatter(*longest["states"][0, :2], color="black", marker="o", label="start")
        ax.scatter(*longest["goal"], color="black", marker="*", s=120, label="goal")
        ax.set(xlabel="x [m]", ylabel="y [m]", title=f"{group}: {scene_name}; original seeds, unchanged safety constraints")
        ax.axis("equal")
        ax.grid(alpha=.25)
        ax.legend(fontsize=9)
        fig.savefig(output/f"{group}_{scene_name}_trajectory.png", dpi=150)
        plt.close(fig)
        fig, axes = plt.subplots(3, 3, figsize=(15, 10), constrained_layout=True)
        titles = ["Goal distance [m]", "Interval minimum surface gap [m]", "Speed [m/s]",
                  "Acceleration [m/s2]", "Yaw rate [rad/s]", "Solver time [ms]",
                  "Theta: horizon mean and min/max", "Plan SRM: shared adaptive evaluation", "Maximum horizon slack [m]"]
        for key in keys:
            d, rec = runs[key].arrays, runs[key].records
            t = np.arange(len(rec))*dt
            color = COLORS[key]
            values = [np.linalg.norm(d["states"][:, :2]-d["goal"], axis=1), d["segment_gaps"].min(axis=1), d["states"][:, 3],
                      d["controls"][:, 0], d["controls"][:, 1], np.array([r["solve_seconds"] for r in rec])*1000,
                      d["theta"].mean(axis=(1, 2)), None, d["slack"].max(axis=(1, 2))]
            # The same adaptive weights score both saved plans. No objective is
            # reoptimized here; this diagnostic is not a collision probability.
            full_weights = runs["full"].arrays["weights"][:common]
            from tools.verify_stage3_results import reference_loss
            plans, samples = d["robot_plans"][:common, 1:], d["samples"][:common]
            velocities = plans[..., 3, None]*np.stack([np.cos(plans[..., 2]), np.sin(plans[..., 2])], axis=-1)
            losses = reference_loss(plans[:, None, :, None, :2], velocities[:, None, :, None, :], samples[..., :2], samples[..., 2:], configs[key]["loss"])
            values[7] = np.sum(np.sort(losses, axis=-1)*full_weights, axis=(1, 2, 3))
            for i, (axis, y) in enumerate(zip(axes.ravel(), values)):
                x = np.arange(len(y))*dt
                if i == 1:
                    x += dt/2
                axis.plot(x, y, color=color, label=LABELS[key], lw=1.4)
                if i == 6:
                    axis.fill_between(t, d["theta"].min(axis=(1, 2)), d["theta"].max(axis=(1, 2)), color=color, alpha=.12)
            rejected = np.array([not r["accepted"] for r in rec])
            axes[1, 2].scatter(t[rejected], values[5][rejected], color=color, marker="x", s=24)
        for axis, title in zip(axes.ravel(), titles):
            axis.set(title=title, xlabel="time [s]")
            axis.grid(alpha=.25)
        axes[0, 1].axhline(0, color="black", lw=.8)
        axes[0, 1].axhline(configs["full"]["safety"]["d_min"], color="0.5", ls=":", lw=.8)
        axes[1, 2].axhline(1000*dt, color="black", ls="--", lw=.8)
        axes[0, 0].legend(fontsize=9)
        fig.suptitle(f"{group}: {scene_name}; x marks fallback cycles; shared-score panel uses common time prefix", fontsize=12)
        fig.savefig(output/f"{group}_{scene_name}_curves.png", dpi=150)
        plt.close(fig)
