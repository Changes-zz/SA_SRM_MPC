"""Stage 4 integrated runner, independent of protected Stage 1–3 entry points."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
from zoneinfo import ZoneInfo
from integration.settings import load_config
from integration.simulation import run_simulation, save_run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--scene", help="Run just this configured scene; otherwise run all")
    parser.add_argument("--animate", action="store_true")
    args = parser.parse_args()
    cfg = load_config(args.config)
    output = args.output or Path(__file__).with_name("results")/datetime.now(ZoneInfo("Asia/Shanghai")).strftime("stage4_%Y%m%d_%H%M%S")
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        parser.error("output must be new or empty to preserve prior results")
    scenes = {args.scene: cfg["scenarios"][args.scene]} if args.scene in cfg["scenarios"] else cfg["scenarios"]
    if args.scene is not None and args.scene not in cfg["scenarios"]:
        parser.error("unknown scene")
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/sa_srm_mpc_matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    from integration.plots import save_plots
    summaries = {}
    for name, scene in scenes.items():
        run = run_simulation(cfg, scene)
        save_run(run, cfg, scene, output/name)
        save_plots(run, cfg, output/name, animate=args.animate and name == "crossing")
        summaries[name] = run.summary
        print(name, json.dumps(run.summary, ensure_ascii=False), flush=True)
    (output/"suite_summary.json").write_text(json.dumps(summaries, indent=2), encoding="utf-8")
    print(f"Results: {output.resolve()}")
    # Formal gate is the independent verifier plus saved test results.
    if not all(s["reached"] and not s["collision"] for s in summaries.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
