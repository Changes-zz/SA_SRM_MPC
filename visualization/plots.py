"""Common renderer for live simulation, static plots and animation replay."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter


class Viewer:
    def __init__(self, states, goal, config):
        self.config = config
        self.goal = np.asarray(goal)
        self.figure = plt.figure(figsize=(12, 8), constrained_layout=True)
        grid = self.figure.add_gridspec(3, 2, width_ratios=[1.05, 1.0])
        self.ax = self.figure.add_subplot(grid[:, 0])
        self.control_ax = self.figure.add_subplot(grid[0, 1])
        self.error_ax = self.figure.add_subplot(grid[1, 1])
        self.speed_ax = self.error_ax.twinx()
        self.time_ax = self.figure.add_subplot(grid[2, 1])
        self.path, = self.ax.plot([], [], "b-", lw=2, label="Executed trajectory")
        self.prediction, = self.ax.plot([], [], "o--", color="orange", ms=2, label="MPC prediction")
        self.ax.plot(*states[0, :2], "ko", ms=5, label="Start")
        self.ax.plot(*goal, "r*", ms=16, label="Goal")
        self.ax.add_patch(plt.Circle(goal, config.simulation["position_tolerance"], fill=False, color="red", alpha=.5))
        self.robot, = self.ax.plot([], [], "bo", ms=7)
        self.heading = self.ax.quiver([states[0, 0]], [states[0, 1]], [0.], [0.],
                                     angles="xy", scale_units="xy", scale=1, color="navy", width=.009)
        self.ax.set_aspect("equal", adjustable="box")
        points = np.vstack([states[:, :2], goal])
        low, high = points.min(axis=0), points.max(axis=0)
        margin = max(.7, float(np.max(high - low)) * .12)
        self.ax.set_xlim(low[0] - margin, high[0] + margin)
        self.ax.set_ylim(low[1] - margin, high[1] + margin)
        self.ax.set(xlabel="x [m]", ylabel="y [m]")
        self.ax.legend(loc="upper left", fontsize=8)
        self.a_line, = self.control_ax.plot([], [], label="Acceleration [m/s²]")
        self.w_line, = self.control_ax.plot([], [], label="Yaw rate [rad/s]")
        self.control_ax.set(ylabel="Control input")
        for name, color in (("acceleration", "C0"), ("yaw_rate", "C1")):
            for bound in config.limits[name]:
                self.control_ax.axhline(bound, ls=":", color=color, alpha=.4)
        self.control_ax.legend(fontsize=8)
        self.distance_line, = self.error_ax.plot([], [], color="C2", label="Goal distance")
        self.speed_line, = self.speed_ax.plot([], [], color="C4", label="Speed")
        self.error_ax.axhline(config.simulation["position_tolerance"], color="C2", ls=":")
        self.speed_ax.axhline(config.simulation["speed_tolerance"], color="C4", ls=":")
        self.error_ax.set_ylabel("Goal distance [m]", color="C2")
        self.speed_ax.set_ylabel("Speed [m/s]", color="C4")
        self.speed_ax.set_ylim(-.05, config.limits["speed"][1] * 1.12)
        self.error_ax.legend(handles=[self.distance_line, self.speed_line], fontsize=8)
        self.solve_line, = self.time_ax.plot([], [], color="C3", label="SLSQP wall time")
        self.time_ax.axhline(config.model["dt"] * 1000, color="k", ls=":", label="Control period")
        self.time_ax.set(xlabel="Simulation time [s]", ylabel="Solve time [ms]")
        self.time_ax.legend(fontsize=8)
        for ax in (self.ax, self.control_ax, self.error_ax, self.time_ax):
            ax.grid(alpha=.25)

    def update(self, states, controls, predictions, solve_times, frame):
        dt = self.config.model["dt"]
        count = len(controls)
        frame = min(frame, count)
        state = states[frame]
        path = states[:frame + 1]
        self.path.set_data(path[:, 0], path[:, 1])
        if count:
            p = predictions[min(frame, count - 1)]
            self.prediction.set_data(p[:, 0], p[:, 1])
        self.robot.set_data([state[0]], [state[1]])
        self.heading.set_offsets(state[:2][None, :])
        length = self.config.visualization["arrow_length"]
        self.heading.set_UVC([length * np.cos(state[2])], [length * np.sin(state[2])])
        self.ax.set_title(f"Stage 1: t={frame * dt:.1f} s | heading={state[2]:.2f} rad")
        control_time = np.arange(frame) * dt
        state_time = np.arange(frame + 1) * dt
        self.a_line.set_data(control_time, controls[:frame, 0])
        self.w_line.set_data(control_time, controls[:frame, 1])
        self.distance_line.set_data(state_time, np.linalg.norm(path[:, :2] - self.goal, axis=1))
        self.speed_line.set_data(state_time, path[:, 3])
        self.solve_line.set_data(control_time, np.asarray(solve_times)[:frame] * 1000)
        for ax in (self.control_ax, self.error_ax, self.time_ax):
            ax.relim()
            ax.autoscale_view()
            ax.set_xlim(0, max(dt, count * dt))
        self.error_ax.set_ylim(bottom=0)
        self.time_ax.set_ylim(bottom=0)
        return [self.path, self.prediction, self.robot, self.heading, self.a_line,
                self.w_line, self.distance_line, self.speed_line, self.solve_line]


def save_plots(result, config, output_dir, animate=False):
    directory = Path(output_dir)
    directory.mkdir(parents=True, exist_ok=True)
    viewer = Viewer(result.states, result.summary["goal"], config)
    times = [r["solve_seconds"] for r in result.records]
    def draw(frame):
        return viewer.update(result.states, result.controls, result.predictions, times, frame)
    draw(len(result.controls))
    viewer.figure.savefig(directory / "overview.png", dpi=config.visualization["dpi"])
    if animate:
        stride = config.visualization["animation_stride"]
        frames = sorted(set([*range(0, len(result.controls) + 1, stride), len(result.controls)]))
        animation = FuncAnimation(viewer.figure, draw, frames=frames, interval=config.model["dt"] * stride * 1000, blit=False)
        animation.save(directory / "motion.gif", writer=PillowWriter(fps=1 / (config.model["dt"] * stride)),
                       dpi=config.visualization["dpi"])
        # Standalone replay with play/pause, frame slider and speed controls.
        html = animation.to_jshtml(fps=1 / (config.model["dt"] * stride), embed_frames=True)
        (directory / "replay.html").write_text("<!doctype html><meta charset='utf-8'><title>Stage 1 MPC replay</title>" + html, encoding="utf-8")
    plt.close(viewer.figure)


class LiveViewer:
    """Use with a GUI Matplotlib backend; callback runs after each real MPC step."""
    def __init__(self, config):
        self.config = config
        self.viewer = None
        self.predictions = []
        self.times = []

    def __call__(self, states, controls, result, goal):
        if self.viewer is None:
            plt.ion()
            self.viewer = Viewer(states, goal, self.config)
            plt.show(block=False)
        self.predictions.append(result.predicted_states)
        self.times.append(result.solve_seconds)
        self.viewer.update(states, controls, np.asarray(self.predictions), self.times, len(controls))
        # Grow view bounds as the robot moves away from the initial extent.
        margin = self.config.visualization["arrow_length"] * 2
        points = np.vstack([states[:, :2], goal])
        self.viewer.ax.set_xlim(points[:, 0].min() - margin, points[:, 0].max() + margin)
        self.viewer.ax.set_ylim(points[:, 1].min() - margin, points[:, 1].max() + margin)
        self.viewer.figure.canvas.draw_idle()
        plt.pause(max(.001, self.config.model["dt"] - result.solve_seconds))
