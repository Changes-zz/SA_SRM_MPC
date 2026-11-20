import numpy as np
from scipy.optimize._numdiff import approx_derivative
from integration.settings import load_config
from integration.evaluation import CycleProblem, batched_risk, rollout_sensitivities, required_clearance
from risk.monte_carlo import prepare_risk_context, evaluate_candidate
from mpc.robot_dynamics import rollout


def setup_problem():
    cfg = load_config()
    n = cfg["base"].model["horizon"]
    times = np.arange(1, n+1)*.1
    means = np.tile([1.6, .7, -.1, -.05], (n, 1))
    means[:, :2] += times[:, None]*means[:, 2:]
    p = {"mean_states": means, "cov_states": np.tile(np.diag([.02, .03, .04, .05]), (n, 1, 1))}
    context = prepare_risk_context([p], 64, np.random.default_rng(42))
    controls = np.column_stack([np.linspace(.1, -.05, n), np.linspace(.2, -.1, n)])
    problem = CycleProblem([0, 0, .1, .4], [4, 1], [.1, .05], context, cfg)
    x = np.r_[controls.ravel(), np.full(n, .01)]
    return cfg, context, problem, x


def test_batched_adapter_exactly_matches_protected_stage3():
    cfg, context, problem, x = setup_problem()
    value = problem.evaluate(x)
    states = value["states"]
    velocities = states[1:, 3, None]*np.column_stack([np.cos(states[1:, 2]), np.sin(states[1:, 2])])
    reference = evaluate_candidate(states[1:, :2], velocities, context, cfg["loss"])
    np.testing.assert_allclose(value["losses"], reference["losses"], atol=1e-14)
    np.testing.assert_allclose(value["risks"], reference["risks"], atol=1e-14)
    np.testing.assert_allclose(value["risk_cost"], reference["total_risk"], atol=1e-13)
    assert value["objective"] == value["goal_cost"]+value["control_cost"]+cfg["risk"]["weight"]*value["risk_cost"]+value["slack_cost"]


def test_objective_and_geometry_jacobians_match_central_differences():
    cfg, context, problem, x = setup_problem()
    value = problem.evaluate(x)
    analytic = value["gradient"].copy()
    numeric = approx_derivative(lambda xx: problem.evaluate(xx)["objective"], x, method="3-point").ravel()
    np.testing.assert_allclose(analytic, numeric, atol=cfg["validation"]["gradient_atol"], rtol=cfg["validation"]["gradient_rtol"])
    jac = problem.evaluate(x)["constraint_jac"].copy()
    numeric_jac = approx_derivative(lambda xx: problem.evaluate(xx)["constraint"], x, method="3-point")
    np.testing.assert_allclose(jac, numeric_jac, atol=1e-7, rtol=1e-6)


def test_model_sensitivity_and_no_risk_side_effects():
    cfg, context, problem, x = setup_problem()
    original = context.samples.copy(), context.weights.copy()
    a = problem.evaluate(x)
    b = problem.evaluate(x.copy())
    assert a is b and problem.evaluations == 1
    np.testing.assert_array_equal(context.samples, original[0])
    np.testing.assert_array_equal(context.weights, original[1])
    n = problem.n
    numeric = approx_derivative(lambda u: rollout(problem.state, u.reshape(n, 2), .1).ravel(), x[:2*n])
    _, jac = rollout_sensitivities(problem.state, x[:2*n].reshape(n, 2), .1)
    np.testing.assert_allclose(jac.reshape(-1, 2*n), numeric, atol=1e-8)


def test_uncertainty_buffer_is_task_chi_square_expression():
    cfg, context, _, _ = setup_problem()
    from scipy.stats import chi2
    expected = (cfg['loss']['robot_radius'] + cfg['loss']['obstacle_radius'] + cfg['safety']['d_min'] +
                np.sqrt(chi2.ppf(.9, 2)*np.linalg.eigvalsh(context.cov_states[..., :2, :2])[..., -1]))
    np.testing.assert_allclose(required_clearance(context, cfg), expected)
