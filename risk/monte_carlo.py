"""Joint 4D sampling and reusable fixed risk inputs; no optimizer integration."""
from dataclasses import dataclass
import numpy as np
from ._validation import finite_array, covariance_stack, count
from .adaptive_theta import compute_prediction_uncertainty, adaptive_theta
from .spectral_risk import spectral_weights, spectral_risk
from .random_loss import random_loss


def validate_prediction(prediction):
    mean = finite_array(prediction["mean_states"], "mean_states")
    cov = covariance_stack(prediction["cov_states"], 4, "cov_states")
    if mean.ndim != 2 or mean.shape[1] != 4 or not len(mean) or cov.shape != (len(mean), 4, 4):
        raise ValueError("prediction must contain mean_states (N,4) and cov_states (N,4,4)")
    for key, expected in (("mean_positions", mean[:, :2]), ("mean_velocities", mean[:, 2:]),
                          ("cov_positions", cov[:, :2, :2])):
        if key in prediction:
            supplied = finite_array(prediction[key], key)
            if supplied.shape != expected.shape or not np.allclose(supplied, expected, atol=1e-12, rtol=1e-12):
                raise ValueError(f"{key} disagrees with the joint state distribution")
    return mean, cov


def sample_obstacle_states(prediction, sample_count, rng):
    """Return (N,M,4); each draw retains position/velocity joint covariance.

    Future-time marginals are sampled separately. No across-time joint process
    distribution is implied by these marginal predictions.
    """
    m = count(sample_count, "sample_count")
    if not isinstance(rng, np.random.Generator):
        raise ValueError("rng must be an explicit numpy.random.Generator")
    mean, covariance = validate_prediction(prediction)
    values, vectors = np.linalg.eigh(covariance)
    # Only numerical negative residuals are clipped; invalid PSD input rejected above.
    root = vectors * np.sqrt(np.maximum(values, 0))[:, None, :]
    noise = rng.standard_normal((len(mean), m, 4))
    return mean[:, None, :] + np.einsum("nmk,njk->nmj", noise, root)


def _immutable(array):
    array = np.ascontiguousarray(array, dtype=float)
    return np.frombuffer(array.tobytes(), dtype=float).reshape(array.shape)


@dataclass(frozen=True)
class FrozenRiskContext:
    mean_states: np.ndarray  # (No,N,4)
    cov_states: np.ndarray   # (No,N,4,4)
    samples: np.ndarray      # (No,N,M,4)
    sigma: np.ndarray        # (No,N)
    theta: np.ndarray        # (No,N)
    weights: np.ndarray      # (No,N,M), rank weights, not state probabilities


def prepare_risk_context(predictions, sample_count, rng, theta_min=0., theta_max=5., sigma_ref=.5,
                         fixed_theta=None):
    if not predictions:
        raise ValueError("at least one obstacle prediction is required")
    count(sample_count, "sample_count")
    validated = [validate_prediction(prediction) for prediction in predictions]
    if any(pair[0].shape != validated[0][0].shape for pair in validated):
        raise ValueError("all obstacles must have the same horizon")
    means = np.stack([p[0] for p in validated])
    covariances = np.stack([p[1] for p in validated])
    sigma = compute_prediction_uncertainty(covariances[:, :, :2, :2])
    if theta_min == theta_max:
        adaptive_theta(sigma, theta_min, theta_min + 1., sigma_ref)
        theta = np.full_like(sigma, theta_min)
    else:
        theta = adaptive_theta(sigma, theta_min, theta_max, sigma_ref)
    if fixed_theta is not None:
        fixed_theta = float(fixed_theta)
        if not np.isfinite(fixed_theta) or fixed_theta < 0:
            raise ValueError('fixed_theta must be finite and nonnegative')
        theta = np.full_like(sigma, fixed_theta)
    weights = np.stack([spectral_weights(t, sample_count) for t in theta.ravel()]).reshape(*theta.shape, sample_count)
    samples = np.stack([sample_obstacle_states(p, sample_count, rng) for p in predictions])
    return FrozenRiskContext(*[_immutable(a) for a in (means, covariances, samples, sigma, theta, weights)])


def evaluate_candidate(robot_positions, robot_velocities, context, loss_parameters):
    """Recalculate losses/risk on fixed samples. Performs no random operations."""
    positions, velocities = finite_array(robot_positions, "robot_positions"), finite_array(robot_velocities, "robot_velocities")
    no, n, m, _ = context.samples.shape
    if positions.shape != (n, 2) or velocities.shape != positions.shape:
        raise ValueError("candidate positions and velocities must have shape (N,2)")
    losses, risks = np.empty((no, n, m)), np.empty((no, n))
    for j in range(no):
        for k in range(n):
            samples = context.samples[j, k]
            losses[j, k] = random_loss(positions[k], velocities[k], samples[:, :2], samples[:, 2:], **loss_parameters)
            risks[j, k] = spectral_risk(losses[j, k], context.weights[j, k])
    return {"losses": losses, "risks": risks, "total_risk": float(risks.sum())}
