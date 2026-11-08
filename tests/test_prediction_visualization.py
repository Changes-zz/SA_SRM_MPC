import json
import os
from pathlib import Path
import subprocess
import sys
from PIL import Image


def test_independent_prediction_cli_exports_figures_and_preserves_prior_records(tmp_path):
    root = Path(__file__).resolve().parents[1]
    directory = tmp_path / "prediction_cli"
    command = [sys.executable, str(root / "prediction_main.py"), "--output", str(directory)]
    env = dict(os.environ, MPLCONFIGDIR="/tmp/sa_srm_mpc_matplotlib")
    result = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert json.loads((directory / "default" / "summary.json").read_text())["passed"]
    for filename in ("prediction_overview.png", "forecast_uncertainty.png"):
        with Image.open(directory / "default" / filename) as img:
            assert img.width >= 1000 and img.height >= 800
    repeated = subprocess.run(command, cwd=root, env=env, capture_output=True, text=True)
    assert repeated.returncode != 0
    assert "preserve prior records" in repeated.stderr
