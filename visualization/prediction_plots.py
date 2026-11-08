"""Scientific plots for Stage 2 only; no MPC imports or objective changes."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
from scipy.stats import chi2, norm


def add_position_ellipse(ax, mean, covariance, probability, **kwargs):
    values, vectors = np.linalg.eigh(covariance)
    if values[0] < -1e-10:
        raise ValueError("cannot draw a non-PSD position covariance")
    order = np.argsort(values)[::-1]
    values, vectors = np.maximum(values[order], 0), vectors[:, order]
    scale = chi2.ppf(probability, df=2)
    angle = np.degrees(np.arctan2(vectors[1, 0], vectors[0, 0]))
    ellipse = Ellipse(mean, 2*np.sqrt(scale*values[0]), 2*np.sqrt(scale*values[1]),
                      angle=angle, **kwargs)
    ax.add_patch(ellipse)
    return ellipse


def save_prediction_plots(run, config, output_dir):
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    index = config.visualization["snapshot_index"]
    future = {key: value[index] for key, value in run.predictions.items()}
    lead_times = np.arange(1, config.model["horizon"]+1) * config.model["dt"]
    probability, dpi = config.visualization["ellipse_probability"], config.visualization["dpi"]
    z = norm.ppf((1 + probability) / 2)
    figure = plt.figure(figsize=(13, 9), constrained_layout=True)
    grid = figure.add_gridspec(3, 2)
    xy = figure.add_subplot(grid[:, 0])
    error = figure.add_subplot(grid[0, 1])
    velocity = figure.add_subplot(grid[1, 1])
    uncertainty = figure.add_subplot(grid[2, 1])
    xy.plot(*run.truth[:, :2].T, color="black", lw=2, label="True CV trajectory")
    xy.scatter(*run.measurements.T, color="gray", marker=".", s=13, alpha=.4, label="Position measurements")
    xy.plot(*run.estimates[:, :2].T, color="C0", lw=1.5, label="KF estimated trajectory")
    xy.plot(*future["mean_positions"].T, "o--", color="C1", ms=3, label="N-step prediction")
    xy.plot(*run.estimates[index, :2], "C1s", ms=7, label=f"Prediction origin (t={run.times[index]:.1f} s)")
    for step in config.visualization["ellipse_steps"]:
        add_position_ellipse(xy, future["mean_positions"][step-1], future["cov_positions"][step-1],
                             probability, edgecolor="C1", facecolor="none", alpha=.65)
    xy.set(xlabel="x [m]", ylabel="y [m]", title="Truth, sensor observations and KF")
    xy.set_aspect("equal", adjustable="datalim")
    xy.legend(fontsize=8, loc="best")
    error.plot(run.times, np.linalg.norm(run.measurements-run.truth[:, :2], axis=1),
               color="gray", alpha=.6, label="Measurement position error")
    error.plot(run.times, np.linalg.norm(run.estimates[:, :2]-run.truth[:, :2], axis=1),
               color="C0", label="KF position error")
    error.axvline(config.simulation["burn_in_samples"]*config.model["dt"], ls=":", color="black", label="RMSE burn-in ends")
    error.set(xlabel="Time [s]", ylabel="Euclidean error [m]")
    error.legend(fontsize=8)
    for axis, color, name in ((2, "C0", "vx"), (3, "C2", "vy")):
        velocity.plot(run.times, run.truth[:, axis], color=color, ls="--", label=f"True {name}")
        velocity.plot(run.times, run.estimates[:, axis], color=color, label=f"Estimated {name}")
        sd = np.sqrt(np.maximum(run.covariances[:, axis, axis], 0))
        velocity.fill_between(run.times, run.estimates[:, axis]-z*sd, run.estimates[:, axis]+z*sd, color=color, alpha=.12)
    velocity.set(xlabel="Time [s]", ylabel="Velocity [m/s]", title=f"Velocity estimate; {probability:.0%} marginal Gaussian bands")
    velocity.legend(fontsize=8, ncol=2)
    for axis, name in ((0, "x std"), (1, "y std")):
        uncertainty.plot(lead_times, np.sqrt(np.maximum(future["cov_positions"][:, axis, axis], 0)), label=name)
    uncertainty.plot(lead_times, np.sqrt(np.maximum(np.linalg.eigvalsh(future["cov_positions"])[:, -1], 0)),
                     "k--", label="Largest-direction std")
    uncertainty.set(xlabel="Forecast lead time [s]", ylabel="Position std [m]", title=f"Open-loop uncertainty from t={run.times[index]:.1f} s")
    uncertainty.legend(fontsize=8)
    figure.suptitle(f"Stage 2 | measurement std={config.filter['measurement_std']:g} m | "
                   f"filter acceleration std={config.filter['acceleration_std']:g} m/s²")
    for ax in (xy, error, velocity, uncertainty):
        ax.grid(alpha=.25)
    figure.savefig(directory / "prediction_overview.png", dpi=dpi)
    plt.close(figure)

    figure, ax = plt.subplots(figsize=(9, 7), constrained_layout=True)
    start = max(0, index-config.visualization["history_samples"]+1)
    past = slice(start, index+1)
    ax.scatter(*run.measurements[past].T, color="gray", s=20, alpha=.5, label="Recent position observations")
    ax.plot(*run.truth[past, :2].T, "k-", label="Recent true trajectory")
    ax.plot(*run.estimates[past, :2].T, "C0-", label="Recent KF estimates")
    true_future = run.truth[index, :2] + lead_times[:, None]*run.truth[index, 2:]
    ax.plot(*true_future.T, "k:", label="True future (offline scoring only)")
    ax.plot(*np.vstack([run.estimates[index, :2], future["mean_positions"]]).T,
            "o--", color="C1", ms=3, label="Predicted mean, tau=1..N")
    ax.plot(*run.estimates[index, :2], "C1s", ms=8, label="Current posterior")
    for i, step in enumerate(config.visualization["ellipse_steps"]):
        add_position_ellipse(ax, future["mean_positions"][step-1], future["cov_positions"][step-1], probability,
            edgecolor="C1", facecolor="C1", alpha=.13,
            label=f"{probability:.0%} 2D Gaussian position ellipses" if i == 0 else None)
        ax.annotate(f"+{step*config.model['dt']:.1f}s", future["mean_positions"][step-1],
                    xytext=(4, 8), textcoords="offset points", fontsize=8)
    ax.autoscale_view()
    ax.set_aspect("equal", adjustable="datalim")
    ax.set(xlabel="x [m]", ylabel="y [m]", title=f"Prediction and uncertainty at t={run.times[index]:.1f} s")
    ax.grid(alpha=.25)
    ax.legend(fontsize=8, loc="best")
    figure.savefig(directory / "forecast_uncertainty.png", dpi=dpi)
    plt.close(figure)


def save_noise_comparison(summaries, config, output_dir):
    r_values, q_values = config.validation["measurement_stds"], config.validation["acceleration_stds"]
    if not all(any(s["measurement_std"] == r and s["filter_acceleration_std"] == q
                   for s in summaries.values()) for r in r_values for q in q_values):
        return
    figure, axes = plt.subplots(1, 3, figsize=(14, 4.5), constrained_layout=True)
    for ax, (key, label) in zip(axes, [("estimated_position_rmse", "Position RMSE [m]"),
                                      ("estimated_velocity_rmse", "Velocity RMSE [m/s]"),
                                      ("last_step_horizon_position_rmse", "2 s forecast RMSE [m]")]):
        data = np.empty((len(q_values), len(r_values)))
        for i, q in enumerate(q_values):
            for j, r in enumerate(r_values):
                data[i, j] = next(s[key] for s in summaries.values()
                                  if s["measurement_std"] == r and s["filter_acceleration_std"] == q)
        plot = ax.imshow(data, origin="lower", aspect="auto", cmap="viridis")
        for (i, j), value in np.ndenumerate(data):
            ax.text(j, i, f"{value:.3f}", ha="center", va="center", color="white" if value < data.mean() else "black")
        ax.set_xticks(range(len(r_values)), [f"{v:g}" for v in r_values])
        ax.set_yticks(range(len(q_values)), [f"{v:g}" for v in q_values])
        ax.set(xlabel="Measurement std [m]", ylabel="Filter acceleration std [m/s²]", title=label)
        figure.colorbar(plot, ax=ax, shrink=.8)
    figure.suptitle("Noise sensitivity | true motion strictly CV (zero process noise) | fixed sensor seed")
    figure.savefig(Path(output_dir) / "noise_comparison.png", dpi=config.visualization["dpi"])
    plt.close(figure)
