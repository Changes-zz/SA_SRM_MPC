import numpy as np
import pytest
from risk.monte_carlo import sample_obstacle_states, prepare_risk_context, evaluate_candidate
from prediction.settings import PredictionConfig


LOSS = dict(robot_radius=.3, obstacle_radius=.3, d_safe=.5, h=.2, kappa=1., v_ref=1.)
JOINT_COV = np.array([[.04, 0, .03, 0], [0, .04, 0, -.03], [.03, 0, .09, 0], [0, -.03, 0, .09]])


def prediction(n=20):
    return {"mean_states": np.tile([1., 0., -.1, 0.], (n, 1)), "cov_states": np.tile(JOINT_COV, (n, 1, 1))}


def test_joint_sampling_recovers_mean_covariance_and_cross_correlation():
    samples = sample_obstacle_states(prediction(1), 200000, np.random.default_rng(42))[0]
    np.testing.assert_allclose(samples.mean(axis=0), [1, 0, -.1, 0], atol=.002)
    np.testing.assert_allclose(np.cov(samples.T), JOINT_COV, atol=.0015)
    assert np.cov(samples.T)[0, 2] > .025
    assert np.cov(samples.T)[1, 3] < -.025


def test_zero_and_rank_deficient_covariance_supported():
    p = prediction(1)
    p["cov_states"][:] = 0
    np.testing.assert_array_equal(sample_obstacle_states(p, 64, np.random.default_rng(2)),
                                  np.tile(p["mean_states"][:, None, :], (1, 64, 1)))
    p["cov_states"][0] = np.ones((4, 4))*.01
    samples = sample_obstacle_states(p, 64, np.random.default_rng(2))
    np.testing.assert_allclose((samples-p["mean_states"][:, None, :])[0, :, 0],
                               (samples-p["mean_states"][:, None, :])[0, :, 2], atol=1e-8)


def test_fixed_multiple_obstacle_context_repeated_evaluation_is_exact():
    rng = np.random.default_rng(2)
    context = prepare_risk_context([prediction(), prediction()], 64, rng)
    state = repr(rng.bit_generator.state)
    before = context.samples.copy(), context.weights.copy()
    positions = np.column_stack([np.linspace(0, 1, 20), np.zeros(20)])
    velocities = np.tile([.5, 0], (20, 1))
    a = evaluate_candidate(positions, velocities, context, LOSS)
    b = evaluate_candidate(positions, velocities, context, LOSS)
    assert a["risks"].shape == (2, 20) and a["losses"].shape == (2, 20, 64)
    np.testing.assert_array_equal(a["losses"], b["losses"])
    np.testing.assert_array_equal(a["risks"], b["risks"])
    assert a["total_risk"] == b["total_risk"]
    assert repr(rng.bit_generator.state) == state
    c = evaluate_candidate(positions + [0, 3], velocities, context, LOSS)
    assert not np.array_equal(a["losses"], c["losses"])
    np.testing.assert_array_equal(context.samples, before[0])
    np.testing.assert_array_equal(context.weights, before[1])
    with pytest.raises(ValueError):
        context.samples[0, 0, 0, 0] = 1
    with pytest.raises(ValueError):
        context.weights.setflags(write=True)


def test_seed_reproducibility_and_next_context_resamples():
    rng = np.random.default_rng(2)
    a = prepare_risk_context([prediction()], 64, rng)
    b = prepare_risk_context([prediction()], 64, np.random.default_rng(2))
    c = prepare_risk_context([prediction()], 64, rng)
    np.testing.assert_array_equal(a.samples, b.samples)
    assert not np.array_equal(a.samples, c.samples)


def test_actual_stage2_output_compatible_without_mutating_predictor():
    predictor = PredictionConfig.load().make_predictor()
    predictor.update([1, 0])
    predictor.update([1.1, .1])
    mean, covariance = predictor.filter.mean, predictor.filter.cov
    p = predictor.predict_horizon()
    context = prepare_risk_context([p], 64, np.random.default_rng(2))
    assert context.samples.shape == (1, 20, 64, 4)
    np.testing.assert_array_equal(predictor.filter.mean, mean)
    np.testing.assert_array_equal(predictor.filter.cov, covariance)
    np.testing.assert_allclose(context.sigma, np.sqrt(np.linalg.eigvalsh(p["cov_positions"])[None, :, -1]))


def test_inconsistent_subblocks_and_non_psd_covariance_rejected():
    p = prediction()
    p["cov_positions"] = np.zeros((20, 2, 2))
    with pytest.raises(ValueError):
        prepare_risk_context([p], 64, np.random.default_rng(2))
    p = prediction()
    p["cov_states"][:, 0, 0] = -1
    with pytest.raises(ValueError):
        sample_obstacle_states(p, 64, np.random.default_rng(2))


def test_invalid_sample_count_rng_and_horizon():
    with pytest.raises(ValueError):
        sample_obstacle_states(prediction(), 0, np.random.default_rng(2))
    with pytest.raises(ValueError):
        sample_obstacle_states(prediction(), 64, None)
    with pytest.raises(ValueError):
        prepare_risk_context([prediction(1), prediction(2)], 64, np.random.default_rng(2))
