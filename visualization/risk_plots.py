"""Stage 3 standalone scientific figures; no navigation/optimization claims."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt


def save_risk_plots(run, config, output_dir):
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    data, summary = run.arrays, run.summary
    dpi = config["visualization"]["dpi"]
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    ax = axes[0, 0]
    ax.plot(data["distances"], data["distance_proximity"], label="Proximity only")
    ax.plot(data["distances"], data["distance_losses"], label="Loss with fixed closing speed")
    ax.set(xlabel="Center distance [m]", ylabel="Loss", title="A: increasing distance")
    ax.legend(fontsize=8)
    ax = axes[0, 1]
    ax.plot(data["closing_speeds"], data["closing_losses"], label="Approaching loss")
    ax.plot(data["closing_speeds"], data["receding_losses"], "--", label="Receding: proximity only")
    ax.set(xlabel="Closing speed [m/s]", ylabel="Loss", title="B/C: speed and receding motion")
    ax.legend(fontsize=8)
    ax = axes[1, 0]
    ax.hist(data["range_losses"], bins=40, color="C2", alpha=.8)
    ax.axvline(summary["loss_upper_bound"], color="red", ls=":", label="1 + kappa")
    ax.set_yscale("log")
    ax.set(xlabel="Random loss", ylabel="Count (log scale)", title=f"D: {len(data['range_losses'])} random states; bounded losses")
    ax.legend(fontsize=8)
    ax = axes[1, 1]
    ax.plot(data["sigma_grid"], data["adaptation_grid"], label="Adaptive theta")
    ax.axvline(config["adaptive"]["sigma_ref"], color="black", ls=":", label="sigma_ref")
    ax.set(xlabel="Largest-direction position std [m]", ylabel="theta", title="Theta depends only on uncertainty")
    ax.legend(fontsize=8)
    for ax in axes.flat:
        ax.grid(alpha=.25)
    fig.suptitle("Stage 3: prescribed random loss and uncertainty adaptation")
    fig.savefig(output / "loss_and_adaptation.png", dpi=dpi)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    for theta, phi, weights in zip(config["experiment"]["plot_thetas"], data["spectral_functions"], data["plot_weights"]):
        axes[0, 0].plot(data["quantiles"], phi, label=f"theta={theta:g}")
        axes[0, 1].plot(np.arange(1, len(weights)+1), weights, label=f"theta={theta:g}")
    axes[0, 0].set(xlabel="Loss quantile u", ylabel="Spectral function phi", title="Normalized exponential spectral functions")
    axes[0, 1].set(xlabel="Sorted-loss rank m", ylabel="Bin weight", title="Exact bin-integrated weights")
    axes[1, 0].plot(data["theta_grid"], data["fixture_risks"], label="Spectral risk")
    axes[1, 0].axhline(data["fixture_losses"].mean(), color="black", ls="--", label="Empirical mean (theta=0)")
    axes[1, 0].set(xlabel="theta", ylabel="Risk", title=f"Fixed loss example: {data['fixture_losses'].tolist()}")
    axes[1, 1].bar(np.arange(1, len(data["fixture_losses"])+1), np.sort(data["fixture_losses"]),
                   color="C0", alpha=.7, label="Ascending sample losses")
    twin = axes[1, 1].twinx()
    twin.plot(np.arange(1, len(data["fixture_losses"])+1), data["fixture_weights"][-1], "o-", color="C1", label="Weights at theta_max")
    twin.set_ylabel("Rank weight", color="C1")
    axes[1, 1].set(xlabel="Sorted-loss rank", ylabel="Loss", title="Larger losses receive larger rank weights")
    for ax in axes.flat:
        ax.grid(alpha=.25)
        ax.legend(fontsize=8, loc="upper left")
    twin.legend(fontsize=8, loc="upper right")
    fig.suptitle("Stage 3: spectral function, weights and SRM")
    fig.savefig(output / "spectral_validation.png", dpi=dpi)
    plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(12, 9), constrained_layout=True)
    snapshot = config["visualization"]["candidate_snapshot_step"]-1
    for j, means in enumerate(data["mean_states"]):
        axes[0, 0].plot(*means[:, :2].T, "k--", alpha=.6, label=f"Obstacle {j+1} mean")
        samples = data["obstacle_samples"][j, snapshot, :, :2]
        axes[0, 0].scatter(*samples.T, s=10, alpha=.25, label=f"Obstacle {j+1} samples at step {snapshot+1}")
    for i, name in enumerate(config["experiment"]["candidates"]):
        axes[0, 0].plot(*data["candidate_positions"][i].T, label=name)
        axes[0, 1].plot(data["times"], data["candidate_risks"][i].sum(axis=0), label=name)
    axes[0, 0].set(xlabel="x [m]", ylabel="y [m]", title="Prescribed candidates and fixed obstacle samples")
    axes[0, 0].set_aspect("equal", adjustable="datalim")
    axes[0, 1].set(xlabel="Prediction lead time [s]", ylabel="Sum over obstacles", title="Candidate SRM (same samples and weights)")
    axes[0, 0].legend(fontsize=7)
    axes[0, 1].legend(fontsize=8)
    samples = data["joint_samples"][:min(2500, len(data["joint_samples"]))]
    axes[1, 0].scatter(samples[:, 0], samples[:, 2], s=5, alpha=.15)
    axes[1, 0].set(xlabel="Sample position x [m]", ylabel="Sample velocity vx [m/s]", title="Joint sampling retains position/velocity correlation")
    im = axes[1, 1].imshow(data["joint_empirical_covariance"], cmap="coolwarm", vmin=-.09, vmax=.09)
    labels = ["x", "y", "vx", "vy"]
    axes[1, 1].set_xticks(range(4), labels)
    axes[1, 1].set_yticks(range(4), labels)
    for (i, j), value in np.ndenumerate(data["joint_empirical_covariance"]):
        axes[1, 1].text(j, i, f"{value:.3f}", ha="center", va="center", fontsize=9)
    axes[1, 1].set_title("Empirical full 4D joint covariance (mixed units)")
    fig.colorbar(im, ax=axes[1, 1], shrink=.8)
    for ax in (axes[0, 0], axes[0, 1], axes[1, 0]):
        ax.grid(alpha=.25)
    fig.suptitle("Stage 3: standalone Monte Carlo evaluation; no MPC optimization")
    fig.savefig(output / "monte_carlo_validation.png", dpi=dpi)
    plt.close(fig)
