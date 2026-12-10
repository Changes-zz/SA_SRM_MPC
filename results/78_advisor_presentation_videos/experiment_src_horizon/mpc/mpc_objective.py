"""Exact task §5.4–5.5 costs; no terminal cost or velocity penalty."""
import numpy as np
from .robot_dynamics import rollout, step_schedule


def goal_cost(predicted_states, goal, weight):
    # tau=1,...,N, excludes current state, includes final state once.
    errors = np.asarray(predicted_states)[1:, :2] - np.asarray(goal)
    return float(weight * np.sum(errors ** 2))


def control_cost(controls, previous_control, r_diagonal, d_diagonal):
    controls = np.asarray(controls)
    changes = np.diff(np.vstack([previous_control, controls]), axis=0)
    return float(np.sum(controls ** 2 * r_diagonal) + np.sum(changes ** 2 * d_diagonal))


def objective(flat_controls, state, goal, previous_control, config):
    controls = np.asarray(flat_controls).reshape(config.model["horizon"], 2)
    states = rollout(state, controls, step_schedule(config.model))
    return (goal_cost(states, goal, config.cost["goal_weight"])
            + control_cost(controls, previous_control, config.cost["control_diagonal"],
                           config.cost["change_diagonal"]))
