"""Independent Stage 3: python3 risk_main.py --output results/my_stage3_run."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
from zoneinfo import ZoneInfo
from risk.experiment import load_config, run_experiment, save_run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    cfg = load_config(args.config)
    output = args.output or Path(__file__).with_name("results") / datetime.now(ZoneInfo("Asia/Shanghai")).strftime("stage3_%Y%m%d_%H%M%S")
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        parser.error("output must be new or empty; preserve prior records")
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/sa_srm_mpc_matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    from visualization.risk_plots import save_risk_plots
    run = run_experiment(cfg)
    save_run(run, cfg, output)
    save_risk_plots(run, cfg, output)
    lines = ["# Stage 3 独立数值验收", "", "| 核验项 | 通过 |", "|---|---|"]
    lines.extend(f"| {name} | {passed} |" for name, passed in run.summary["checks"].items())
    lines.extend(["", f"ρ(theta=0) = {run.summary['fixture_risk_theta_zero']:.12f}",
                  f"ρ(theta_max) = {run.summary['fixture_risk_theta_max']:.12f}", "",
                  "候选轨迹仅用于独立风险评价，不代表经过 MPC 优化或具有避障保证。"])
    (output / "acceptance.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(json.dumps(run.summary, ensure_ascii=False, indent=2))
    print(f"Results: {output.resolve()}")
    if not run.summary["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
