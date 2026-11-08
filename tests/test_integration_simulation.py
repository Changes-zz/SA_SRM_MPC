from copy import deepcopy
import numpy as np
from integration.settings import load_config
from integration.simulation import run_simulation, segment_surface_gaps


def test_segment_audit_catches_between_sample_collision():
    gap = segment_surface_gaps([0, 0], [1, 0], [[.5, -1]], [[.5, 1]], .6)
    np.testing.assert_allclose(gap, [-.6])


def test_short_closed_loop_dimensions_and_one_context_per_cycle():
    cfg = deepcopy(load_config())
    cfg["simulation"]["max_steps"] = 3
    run = run_simulation(cfg, cfg["scenarios"]["crossing"])
    assert run.arrays["states"].shape == (4, 4)
    assert run.arrays["samples"].shape == (3, 1, 20, 64, 4)
    assert run.summary["context_preparations"] == 3
    np.testing.assert_allclose(run.arrays["robot_plans"][:, 1], run.arrays["states"][1:])
    assert not run.summary["collision"]
    assert run.summary["max_constraint_violation"] < 1e-10
