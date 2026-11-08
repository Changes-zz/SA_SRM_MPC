from copy import deepcopy
from unittest.mock import patch
import numpy as np
import pytest
from integration.settings import load_config
from integration.solver import IntegratedSolver
from integration.evaluation import CycleProblem, required_clearance
from final_validation.experiment import FixedThetaSolver, variant_config, different_paths, metric_summary, pair_fairness, run_variant
from tests.test_integration_math import setup_problem


def test_variants_change_only_the_declared_parameter_and_never_mutate_base():
    cfg = load_config()
    assert different_paths(cfg["risk"], variant_config(cfg, "lambda_zero")["risk"]) == ["weight"]
    assert cfg["risk"]["weight"] == 2.
    assert different_paths(cfg["risk"], variant_config(cfg, "fixed_theta")["risk"]) == []
    with pytest.raises(ValueError):
        variant_config(cfg, "unrequested")


def test_fixed_theta_replaces_only_rank_preference_and_keeps_rng_samples_safety():
    cfg, original, _, _ = setup_problem()
    p = {"mean_states": original.mean_states[0], "cov_states": original.cov_states[0]}
    rng_a, rng_b = np.random.default_rng(19), np.random.default_rng(19)
    a = IntegratedSolver(cfg).prepare_context([p], rng_a)
    b = FixedThetaSolver(cfg, 2.5).prepare_context([p], rng_b)
    for key in ("mean_states", "cov_states", "samples", "sigma"):
        np.testing.assert_array_equal(getattr(a, key), getattr(b, key))
    np.testing.assert_array_equal(required_clearance(a, cfg), required_clearance(b, cfg))
    assert rng_a.bit_generator.state == rng_b.bit_generator.state
    assert np.all(b.theta == 2.5) and not np.array_equal(a.weights, b.weights)
    for array in (b.theta, b.weights):
        with pytest.raises(ValueError):
            array.setflags(write=True)


@pytest.mark.parametrize("theta", [-1., float("nan"), float("inf")])
def test_fixed_theta_invalid_choice_rejected(theta):
    with pytest.raises(ValueError):
        FixedThetaSolver(load_config(), theta)


def test_every_solver_evaluation_uses_unchanged_context_and_does_not_draw_rng():
    cfg, context, _, _ = setup_problem()
    p = {"mean_states": context.mean_states[0], "cov_states": context.cov_states[0]}
    rng, snapshots, calls = np.random.default_rng(22), {}, []
    original_evaluate = CycleProblem.evaluate
    def checked(problem, x):
        current = tuple(getattr(problem.context, key).tobytes() for key in ("samples", "theta", "weights"))
        state = deepcopy(rng.bit_generator.state)
        if not snapshots:
            snapshots.update(context=current, rng=state)
        assert current == snapshots["context"] and state == snapshots["rng"]
        assert not problem.context.samples.flags.writeable
        value = original_evaluate(problem, x)
        assert rng.bit_generator.state == state
        calls.append(1)
        return value
    with patch.object(CycleProblem, "evaluate", checked):
        solver = IntegratedSolver(cfg)
        solver.solve([0, 0, 0, .2], [4, 0], [0, 0], [p], rng)
    assert solver.context_preparations == 1 and len(calls) > 5


def test_metrics_include_initial_actual_input_and_split_failures_from_guards():
    from types import SimpleNamespace
    cfg = load_config()
    data = {"controls": np.array([[1., .2], [-1., .1]]),
            "states": np.array([[0, 0, 0, 0], [3, 4, 0, 0], [3, 5, 0, 0]])}
    records = [{"solver_success": False, "accepted": False}, {"solver_success": True, "accepted": False}]
    summary = {"simulation_seconds": .2, "reached": False}
    m = metric_summary(SimpleNamespace(arrays=data, records=records, summary=summary), cfg, .06)
    assert m["path_length_m"] == 6 and m["arrival_seconds"] is None
    assert m["acceleration_total_variation"] == 3
    assert m["raw_solver_failures"] == m["successful_solver_guard_rejections"] == 1
    assert m["fallback_count"] == 2 and m["pipeline_average_seconds"] == .03


def test_short_pair_fairness_detects_changed_measurements_and_factory_restores():
    from integration import simulation
    cfg = load_config()
    cfg["simulation"]["max_steps"] = 2
    scene = cfg["scenarios"]["crossing"]
    original = simulation.IntegratedSolver
    a, ca, _ = run_variant(cfg, scene, "full", 2.5)
    b, cb, _ = run_variant(cfg, scene, "fixed_theta", 2.5)
    assert simulation.IntegratedSolver is original
    assert pair_fairness(a, b, "fixed_theta", ca, cb)["passed"]
    b.arrays["measurements"][0, 0, 0] += .001
    with pytest.raises(AssertionError):
        pair_fairness(a, b, "fixed_theta", ca, cb)


def test_integrated_warm_start_shifts_controls_and_slack_then_repairs_for_new_prediction():
    from scipy.optimize import minimize
    from mpc.constraints import project_controls
    from mpc.robot_dynamics import rollout
    cfg, context, _, _ = setup_problem()
    p = {"mean_states": context.mean_states[0], "cov_states": context.cov_states[0]}
    solver = IntegratedSolver(cfg)
    first = solver.solve([0, 0, 0, .2], [4, 0], [0, 0], [p], np.random.default_rng(17))
    assert first.accepted
    with patch("integration.solver.minimize", wraps=minimize) as observed:
        second = solver.solve(first.states[1], [4, 0], first.controls[0], [p], np.random.default_rng(18))
    assert second.warm_started
    seed = observed.call_args.args[1]
    n = cfg["model"]["horizon"]
    expected = project_controls(np.vstack([first.controls[1:], first.controls[-1]]), first.states[1, 3], cfg["base"])
    np.testing.assert_array_equal(seed[:2*n].reshape(n, 2), expected)
    states = rollout(first.states[1], expected, cfg["model"]["dt"])
    depth = required_clearance(second.context, cfg)-np.linalg.norm(states[None, 1:, :2]-second.context.mean_states[..., :2], axis=-1)
    expected_slack = np.maximum(np.maximum(depth, 0), np.column_stack([first.slack[:, 1:], first.slack[:, -1]]))
    np.testing.assert_array_equal(seed[2*n:].reshape(expected_slack.shape), expected_slack)
