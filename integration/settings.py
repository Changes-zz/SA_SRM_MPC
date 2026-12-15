"""Independent integration settings, reusing the protected Stage 1 base schema."""
from copy import deepcopy
from pathlib import Path
import numpy as np
import yaml
from settings import Config
from prediction.kalman_filter import KalmanFilter, acceleration_process_covariance
from risk.random_loss import random_loss
from risk.adaptive_theta import adaptive_theta


def load_config(path=None):
    path = Path(path) if path else Path(__file__).resolve().parents[1]/"integration_config.yaml"
    with path.open(encoding="utf-8") as stream:
        cfg = yaml.safe_load(stream)
    base_path = path.parent/cfg["base_mpc"]
    base = deepcopy(Config.load(base_path))
    base.model.update({key: cfg["model"][key] for key in ("dt", "horizon")})
    base.solver.update(cfg["solver"])
    base.simulation.update({key: cfg["simulation"][key] for key in ("max_steps", "position_tolerance", "speed_tolerance")})
    base.validate()
    cfg["base"] = base
    static = np.asarray(cfg.get('static_obstacles', []), dtype=float)
    if static.size and (static.ndim != 2 or static.shape[1] != 3 or
                        not np.isfinite(static).all() or np.any(static[:, 2] <= 0)):
        raise ValueError('static_obstacles must be [x, y, radius] rows with positive radii')
    if not isinstance(cfg["model"]["sample_count"], int) or cfg["model"]["sample_count"] < 1:
        raise ValueError("sample_count must be a positive integer")
    params = {key: cfg["risk"][key] for key in ("theta_min", "theta_max", "sigma_ref")}
    if params['theta_min'] == params['theta_max']:
        params['theta_max'] = params['theta_min'] + 1.
    adaptive_theta([0], **params)
    random_loss([0, 0], [0, 0], [[1, 0]], [[0, 0]], **cfg["loss"])
    f = cfg["filter"]
    KalmanFilter(f["initial_mean"], np.diag(f["initial_covariance_diagonal"]),
                 acceleration_process_covariance(base.model["dt"], f["acceleration_std"]), np.eye(2)*f["measurement_std"]**2,
                 base.model["dt"])
    if f["measurement_std"] <= 0 or not 0 < cfg["safety"]["delta"] < 1:
        raise ValueError("measurement std must be positive and delta in (0,1)")
    for group, keys in (("risk", ("weight",)), ("safety", ("d_min", "first_step_slack_limit", "first_step_min_surface_gap"))):
        for key in keys:
            if not np.isfinite(cfg[group][key]) or cfg[group][key] < 0:
                raise ValueError(f"invalid {group}.{key}")
    if not np.isfinite(cfg["safety"]["slack_weight"]) or cfg["safety"]["slack_weight"] <= 0:
        raise ValueError("slack_weight must be positive")
    if (not np.isfinite(cfg['safety'].get('static_knot_margin', .005)) or
            cfg['safety'].get('static_knot_margin', .005) < 0):
        raise ValueError('static_knot_margin must be finite and nonnegative')
    if (not np.isfinite(cfg['solver'].get('static_solve_budget', .12)) or
            cfg['solver'].get('static_solve_budget', .12) <= 0):
        raise ValueError('static_solve_budget must be finite and positive')
    if not np.isfinite(cfg['solver'].get('static_ftol', 1e-4)) or cfg['solver'].get('static_ftol', 1e-4) <= 0:
        raise ValueError('static_ftol must be finite and positive')
    for scene in cfg["scenarios"].values():
        state, goal, obstacles = (np.asarray(scene[key], float) for key in ("initial_state", "goal", "obstacles"))
        if state.shape != (4,) or goal.shape != (2,) or obstacles.ndim != 2 or obstacles.shape[1] != 4:
            raise ValueError("invalid integration scene shapes")
        if not all(np.isfinite(value).all() for value in (state, goal, obstacles)):
            raise ValueError("nonfinite scene")
    return cfg


def serializable_config(cfg):
    return {key: (value.as_dict() if key == "base" else value) for key, value in cfg.items()}
