from pathlib import Path
import json
import os
import subprocess
import sys
import numpy as np
from PIL import Image
from risk.experiment import load_config, run_experiment, save_run


def test_complete_independent_risk_experiment_and_reproducibility(tmp_path):
    cfg = load_config()
    a, b = run_experiment(cfg), run_experiment(cfg)
    assert a.summary["passed"] and all(a.summary["checks"].values())
    assert a.summary["fixture_risk_theta_zero"] == .35
    for key in a.arrays:
        np.testing.assert_array_equal(a.arrays[key], b.arrays[key])
    save_run(a, cfg, tmp_path)
    with np.load(tmp_path / "risk_data.npz") as data:
        np.testing.assert_array_equal(data["obstacle_samples"], a.arrays["obstacle_samples"])
        np.testing.assert_array_equal(data["candidate_risks"], a.arrays["candidate_risks"])
    assert json.loads((tmp_path / "summary.json").read_text())["passed"]


def test_risk_cli_exports_figures_and_rejects_overwrite(tmp_path):
    root = Path(__file__).resolve().parents[1]
    output = tmp_path / "risk_cli"
    command = [sys.executable, str(root / "risk_main.py"), "--output", str(output)]
    env = dict(os.environ, MPLCONFIGDIR="/tmp/sa_srm_mpc_matplotlib")
    run = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    for name in ("loss_and_adaptation.png", "spectral_validation.png", "monte_carlo_validation.png"):
        with Image.open(output / name) as img:
            assert img.width >= 1000 and img.height >= 800
    repeated = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
    assert repeated.returncode != 0 and "preserve prior records" in repeated.stderr
