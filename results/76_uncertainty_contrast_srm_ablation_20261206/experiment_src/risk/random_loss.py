"""Task §4.1 proximity × bounded relative-closing-speed amplification."""
import numpy as np
from scipy.special import expit
from ._validation import finite_array, scalar


def loss_components(robot_position, robot_velocity, obstacle_positions, obstacle_velocities,
                    robot_radius, obstacle_radius, d_safe, h, kappa, v_ref,
                    direction_epsilon=1e-9):
    robot_position = finite_array(robot_position, "robot_position")
    robot_velocity = finite_array(robot_velocity, "robot_velocity")
    positions = finite_array(obstacle_positions, "obstacle_positions")
    velocities = finite_array(obstacle_velocities, "obstacle_velocities")
    if robot_position.shape != (2,) or robot_velocity.shape != (2,):
        raise ValueError("robot position and velocity must have shape (2,)")
    if positions.ndim != 2 or positions.shape[1] != 2 or not len(positions) or velocities.shape != positions.shape:
        raise ValueError("obstacle positions and velocities must have matching nonempty (M,2) shapes")
    rr, ro, ds = (scalar(v, name) for v, name in ((robot_radius, "robot_radius"),
                                               (obstacle_radius, "obstacle_radius"), (d_safe, "d_safe")))
    h, kappa, v_ref = scalar(h, "h", True), scalar(kappa, "kappa"), scalar(v_ref, "v_ref", True)
    eps = scalar(direction_epsilon, "direction_epsilon", True)
    relative_position = robot_position - positions
    center_distance = np.hypot(relative_position[:, 0], relative_position[:, 1])
    direction = relative_position / np.maximum(center_distance[:, None], eps)
    gap = center_distance - rr - ro
    closing = np.maximum(0., -np.sum(direction * (robot_velocity - velocities), axis=1))
    proximity = expit((ds-gap) / h)
    # Algebraically c²/(c²+v_ref²); hypot avoids overflowing either square.
    speed_fraction = (closing / np.hypot(closing, v_ref))**2
    losses = proximity * (1 + kappa * speed_fraction)
    return {"center_distance": center_distance, "surface_gap": gap, "closing_speed": closing,
            "proximity": proximity, "losses": losses}


def random_loss(robot_position, robot_velocity, obstacle_positions, obstacle_velocities,
                robot_radius, obstacle_radius, d_safe, h, kappa, v_ref,
                direction_epsilon=1e-9):
    """Vectorized inputs (2,), (2,), (M,2), (M,2); returns losses (M,)."""
    return loss_components(robot_position, robot_velocity, obstacle_positions, obstacle_velocities,
                           robot_radius, obstacle_radius, d_safe, h, kappa, v_ref, direction_epsilon)["losses"]
