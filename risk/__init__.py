"""Stage 3 standalone loss and spectral risk; no MPC integration."""
from .random_loss import random_loss
from .adaptive_theta import compute_prediction_uncertainty, adaptive_theta
from .spectral_risk import spectral_function, spectral_weights, spectral_risk

__all__ = ["random_loss", "compute_prediction_uncertainty", "adaptive_theta",
           "spectral_function", "spectral_weights", "spectral_risk"]
