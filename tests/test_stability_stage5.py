from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import patch
from pathlib import Path
import numpy as np
import yaml
from integration.settings import load_config
from integration.solver import IntegratedSolver
from integration.evaluation import CycleProblem
from integration.simulation import run_simulation
from mpc.mpc_objective import control_cost
from risk.monte_carlo import prepare_risk_context, evaluate_candidate


def prediction(mean_x=4.):
    return {"mean_states": np.tile([mean_x, 0, 0, 0], (20, 1)),
            "cov_states": np.tile(np.diag([.01, .01, .04, .04]), (20, 1, 1))}


def test_parameter_override_reaches_dynamics_sampler_and_solver(tmp_path):
    root = Path(__file__).resolve().parents[1]
    cfg_text = yaml.safe_load((root/"integration_config.yaml").read_text())
    cfg_text["base_mpc"] = str(root/"config.yaml")
    cfg_text["model"] = dict(dt=.2, horizon=12, sample_count=24)
    path = tmp_path/"config.yaml"
    path.write_text(yaml.safe_dump(cfg_text))
    cfg = load_config(path)
    assert cfg["base"].model == {"dt": .2, "horizon": 12}
    p = prediction(8)
    p = {key: value[:12] for key, value in p.items()}
    result = IntegratedSolver(cfg).solve([0, 0, 0, .1], [4, 0], [0, 0], [p], np.random.default_rng(2))
    assert result.accepted
    assert result.controls.shape == (12, 2) and result.context.samples.shape == (1, 12, 24, 4)
    np.testing.assert_allclose(result.states[1, 0], .02)
    np.testing.assert_allclose(result.states[1, 3], .1+result.controls[0, 0]*.2)


def test_multiple_obstacle_adapter_is_sum_of_independent_stage3_risks():
    cfg = load_config()
    context = prepare_risk_context([prediction(2), prediction(3)], 64, np.random.default_rng(2))
    problem = CycleProblem([0, 0, .2, .3], [5, 0], [0, 0], context, cfg)
    x = np.r_[np.zeros(40), np.full(40, .01)]
    value = problem.evaluate(x)
    states = value["states"][1:]
    velocity = states[:, 3, None]*np.column_stack([np.cos(states[:, 2]), np.sin(states[:, 2])])
    reference = evaluate_candidate(states[:, :2], velocity, context, cfg["loss"])
    np.testing.assert_allclose(value["risks"], reference["risks"], atol=1e-14)
    assert value["slack"].shape == (2, 20) and value["constraint_jac"].shape == (40, 80)


def test_first_step_slack_guard_discards_successful_but_severely_relaxed_plan():
    cfg = load_config()
    solver = IntegratedSolver(cfg)
    fake = SimpleNamespace(x=np.r_[np.zeros(40), np.full(20, .1)], fun=1., success=True, status=0, message="fixture", nit=1)
    with patch("integration.solver.minimize", return_value=fake):
        result = solver.solve([0, 0, 0, .5], [5, 0], [0, 0], [prediction(4)], np.random.default_rng(2))
    assert result.solver_success and not result.accepted
    assert result.fallback_reason == "first_step_slack_guard"
    np.testing.assert_allclose(result.controls[0], [-1, 0])
    assert solver.seed_solver._last_controls is None


def test_mean_gap_guard_is_separate_from_slack_feasibility():
    cfg = deepcopy(load_config())
    cfg["safety"]["first_step_slack_limit"] = 2.
    fake = SimpleNamespace(x=np.r_[np.zeros(40), np.ones(20)], fun=1., success=True, status=0, message="fixture", nit=1)
    with patch("integration.solver.minimize", return_value=fake):
        center = cfg['loss']['robot_radius'] + cfg['loss']['obstacle_radius'] + .03
        result = IntegratedSolver(cfg).solve([0, 0, 0, .5], [5, 0], [0, 0], [prediction(center)], np.random.default_rng(2))
    assert not result.accepted and result.fallback_reason == "first_step_mean_gap_guard"


def test_fallback_actual_control_is_next_cycle_delta_u_reference():
    cfg = deepcopy(load_config())
    cfg["simulation"]["max_steps"] = 2
    scene = dict(initial_state=[0, 0, 0, .5], goal=[4, 0], obstacles=[])
    from integration.solver import minimize as original_minimize
    calls = []
    def injected(*args, **kwargs):
        calls.append(1)
        if len(calls) == 1:
            return SimpleNamespace(x=np.zeros(40), fun=0., success=False, status=9, message="fixture", nit=1)
        return original_minimize(*args, **kwargs)
    with patch("integration.solver.minimize", side_effect=injected):
        run = run_simulation(cfg, scene)
    assert len(run.records) == 2 and not run.records[0]["accepted"] and run.records[1]["accepted"]
    np.testing.assert_allclose(run.arrays["controls"][0], [-1, 0])
    cost = cfg["base"].cost
    expected = control_cost(run.arrays["planned_controls"][1], [-1, 0], cost["control_diagonal"], cost["change_diagonal"])
    wrong = control_cost(run.arrays["planned_controls"][1], [0, 0], cost["control_diagonal"], cost["change_diagonal"])
    assert abs(expected-run.records[1]["control_cost"]) < 1e-12
    assert abs(expected-wrong) > 1e-3


def test_invalid_initial_data_is_rejected_before_slsqp():
    solver = IntegratedSolver(load_config())
    for state in ([0, 0, 0, 2], [0, 0, np.nan, 0]):
        with patch("integration.solver.minimize") as mock:
            try:
                solver.solve(state, [5, 0], [0, 0], [], np.random.default_rng(2))
            except ValueError:
                pass
            else:
                raise AssertionError("invalid input accepted")
            mock.assert_not_called()
