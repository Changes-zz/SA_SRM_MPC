import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image

from environment.simulation import simulate, save_result
from settings import Config


def test_saved_records_preserve_predictions_controls_and_csv(tmp_path):
    cfg = Config.load()
    cfg.simulation["max_steps"] = 2
    result = simulate(cfg)
    save_result(result, cfg, tmp_path)
    data = np.load(tmp_path / "trajectory.npz")
    np.testing.assert_array_equal(data["controls"], result.controls)
    np.testing.assert_array_equal(data["predictions"], result.predictions)
    records = json.loads((tmp_path / "solver_records.json").read_text())
    assert len(records) == 2 and records[1]["warm_started"]
    assert records[0]["objective"] == records[0]["goal_cost"] + records[0]["control_cost"]
    assert len((tmp_path / "states.csv").read_text().splitlines()) == 4
    assert len((tmp_path / "controls_solver.csv").read_text().splitlines()) == 3
    assert "mpc/mpc_solver.py" in json.loads((tmp_path / "provenance.json").read_text())["sources_sha256"]


def test_cli_headless_plot_export_and_prevent_overwrite(tmp_path):
    root = Path(__file__).resolve().parents[1]
    directory = tmp_path / "cli"
    command = [sys.executable, str(root / "main.py"), "--initial-state", "5", "3", "0", "0", "--output", str(directory)]
    env = dict(os.environ, MPLCONFIGDIR="/tmp/sa_srm_mpc_matplotlib")
    result = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    with Image.open(directory / "default" / "overview.png") as img:
        assert img.width > 1000 and img.height > 700
    assert json.loads((directory / "default" / "summary.json").read_text())["reached"]
    repeated = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
    assert repeated.returncode != 0
    assert "preserve prior records" in repeated.stderr
