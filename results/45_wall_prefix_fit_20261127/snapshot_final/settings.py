"""Central configuration; no prediction/risk parameters are active in Stage 1."""
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass(frozen=True)
class Config:
    model: dict
    limits: dict
    cost: dict
    solver: dict
    simulation: dict
    visualization: dict

    @classmethod
    def load(cls, path=None):
        path = Path(path) if path else Path(__file__).with_name("config.yaml")
        with path.open(encoding="utf-8") as stream:
            cfg = cls(**yaml.safe_load(stream))
        cfg.validate()
        return cfg

    def validate(self):
        if not np.isfinite(self.model["dt"]) or self.model["dt"] <= 0:
            raise ValueError("dt must be positive and finite")
        if not isinstance(self.model["horizon"], int) or self.model["horizon"] < 2:
            raise ValueError("horizon must be an integer >= 2")
        for name in ("speed", "acceleration", "yaw_rate"):
            bounds = np.asarray(self.limits[name], dtype=float)
            if bounds.shape != (2,) or not np.isfinite(bounds).all() or bounds[0] > bounds[1]:
                raise ValueError(f"invalid {name} bounds")
        if self.limits["speed"][0] != 0 or self.limits["speed"][1] <= 0:
            raise ValueError("Stage 1 requires forward speed with lower bound zero")
        for name in ("acceleration", "yaw_rate"):
            if not self.limits[name][0] < 0 < self.limits[name][1]:
                raise ValueError(f"{name} bounds must straddle zero")
        if not np.isfinite(self.cost["goal_weight"]) or self.cost["goal_weight"] <= 0:
            raise ValueError("goal_weight must be positive")
        for name in ("control_diagonal", "change_diagonal"):
            val = np.asarray(self.cost[name], dtype=float)
            if val.shape != (2,) or not np.isfinite(val).all() or np.any(val < 0):
                raise ValueError(f"invalid {name}")
        for name in ("position_tolerance", "speed_tolerance"):
            val = self.simulation[name]
            if not np.isfinite(val) or val <= 0:
                raise ValueError(f"{name} must be positive")
        for name in ("ftol", "constraint_tolerance", "seed_heading_tolerance", "restart_acceleration_threshold"):
            if not np.isfinite(self.solver[name]) or self.solver[name] <= 0:
                raise ValueError(f"invalid solver {name}")
        for val in (self.solver["max_iterations"], self.simulation["max_steps"],
                    self.visualization["animation_stride"], self.visualization["dpi"]):
            if not isinstance(val, int) or val < 1:
                raise ValueError("iteration, step and display counts must be positive integers")
        for name, shape in (("initial_state", (4,)), ("goal", (2,)), ("previous_control", (2,))):
            val = np.asarray(self.simulation[name], dtype=float)
            if val.shape != shape or not np.isfinite(val).all():
                raise ValueError(f"invalid {name}")

    def as_dict(self):
        from dataclasses import asdict
        return asdict(self)
