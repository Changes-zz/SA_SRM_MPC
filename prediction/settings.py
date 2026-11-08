"""Stage 2 experimental settings; does not alter Stage 1 configuration."""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
import yaml
from .kalman_filter import vector, covariance, transition_matrix, acceleration_process_covariance
from .obstacle_predictor import ObstaclePredictor


@dataclass
class PredictionConfig:
    model: dict
    filter: dict
    simulation: dict
    validation: dict
    visualization: dict

    @classmethod
    def load(cls, path=None):
        path = Path(path) if path else Path(__file__).resolve().parents[1] / "prediction_config.yaml"
        with path.open(encoding="utf-8") as stream:
            result = cls(**yaml.safe_load(stream))
        result.validate()
        return result

    def validate(self):
        transition_matrix(self.model["dt"])
        ObstaclePredictor._check_horizon(self.model["horizon"])
        vector(self.filter["initial_mean"], 4, "filter initial mean")
        vector(self.simulation["true_initial_state"], 4, "true initial state")
        diagonal = vector(self.filter["initial_covariance_diagonal"], 4, "initial covariance diagonal")
        covariance(np.diag(diagonal), 4, "initial P")
        acceleration_process_covariance(self.model["dt"], self.filter["acceleration_std"])
        for value in [self.filter["measurement_std"], *self.validation["measurement_stds"]]:
            if not np.isfinite(value) or value <= 0:
                raise ValueError("measurement std must be positive and finite")
        for value in self.validation["acceleration_stds"]:
            acceleration_process_covariance(self.model["dt"], value)
        count, burn = self.simulation["sample_count"], self.simulation["burn_in_samples"]
        for value in (count, burn, self.simulation["seed"], self.visualization["snapshot_index"],
                      self.visualization["history_samples"], self.visualization["dpi"]):
            if isinstance(value, bool) or not isinstance(value, int) or value < 0:
                raise ValueError("counts, indices and seed must be nonnegative integers")
        if count < 2 or not 0 <= burn < count or self.visualization["snapshot_index"] >= count:
            raise ValueError("invalid sample_count, burn-in or snapshot index")
        if self.visualization["dpi"] < 1 or self.visualization["history_samples"] < 1:
            raise ValueError("dpi and history_samples must be positive")
        if not 0 < self.visualization["ellipse_probability"] < 1:
            raise ValueError("ellipse_probability must be in (0,1)")
        for step in self.visualization["ellipse_steps"]:
            ObstaclePredictor._check_horizon(step)
            if step > self.model["horizon"]:
                raise ValueError("ellipse step exceeds horizon")
        if not self.validation["measurement_stds"] or not self.validation["acceleration_stds"]:
            raise ValueError("noise sensitivity lists must not be empty")
        for key in ("algebra_tolerance", "covariance_tolerance", "velocity_rmse_limit", "regression_atol"):
            if not np.isfinite(self.validation[key]) or self.validation[key] <= 0:
                raise ValueError(f"invalid validation {key}")

    @property
    def q(self):
        return acceleration_process_covariance(self.model["dt"], self.filter["acceleration_std"])

    @property
    def r(self):
        return np.eye(2) * self.filter["measurement_std"] ** 2

    def make_predictor(self):
        return ObstaclePredictor(self.filter["initial_mean"], np.diag(self.filter["initial_covariance_diagonal"]),
                                 self.q, self.r, **self.model)

    def as_dict(self):
        from dataclasses import asdict
        return asdict(self)
