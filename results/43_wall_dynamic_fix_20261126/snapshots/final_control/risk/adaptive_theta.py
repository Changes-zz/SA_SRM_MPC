"""Task §4.2–4.3: uncertainty alone determines theta."""
import numpy as np
from ._validation import finite_array, scalar, covariance_stack


def compute_prediction_uncertainty(position_covariances):
    """(N,2,2) -> (N,); also supports obstacle batch (No,N,2,2)."""
    covariance = covariance_stack(position_covariances, 2, "position_covariances")
    return np.sqrt(np.maximum(np.linalg.eigvalsh(covariance)[..., -1], 0.))


def adaptive_theta(sigma, theta_min=0., theta_max=5., sigma_ref=.5):
    sigma = finite_array(sigma, "sigma")
    if np.any(sigma < 0):
        raise ValueError("sigma must be nonnegative")
    lo, hi, reference = scalar(theta_min, "theta_min"), scalar(theta_max, "theta_max"), scalar(sigma_ref, "sigma_ref", True)
    if hi <= lo:
        raise ValueError("theta_max must exceed theta_min")
    return lo + (hi-lo) * np.minimum(sigma/reference, 1.)
