"""Run Stage 1 only. Examples: python3 main.py --suite; --live; --animate."""
import argparse
from copy import deepcopy
from datetime import datetime
import json
import os
from pathlib import Path
from zoneinfo import ZoneInfo

from settings import Config
from environment.simulation import simulate, save_result


def benchmark_scenarios(config):
    """Initial trial acceptance scenarios, not formal comparative experiments."""
    cases = {"default": (config.simulation["initial_state"], config.simulation["goal"])}
    cases.update({name: (case["initial_state"], case["goal"])
                  for name, case in config.simulation["validation_scenarios"].items()})
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--suite", action="store_true", help="Run all Stage 1 acceptance scenarios")
    parser.add_argument("--animate", action="store_true", help="Export default-case GIF and standalone HTML replay")
    parser.add_argument("--live", action="store_true", help="Show actual closed-loop updates (GUI backend required)")
    parser.add_argument("--initial-state", nargs=4, type=float, metavar=("X", "Y", "PSI", "V"))
    parser.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"))
    args = parser.parse_args()
    if args.suite and (args.initial_state is not None or args.goal is not None):
        parser.error("custom initial state/goal cannot be combined with --suite")
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/sa_srm_mpc_matplotlib")
    import matplotlib
    if not args.live:
        matplotlib.use("Agg")
    elif "agg" == matplotlib.get_backend().lower():
        parser.error("--live requires a GUI backend; use --animate for headless replay")
    from visualization.plots import LiveViewer, save_plots
    cfg = Config.load(args.config)
    output = args.output or Path(__file__).with_name("results") / datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S")
    if output.exists() and any(output.iterdir()):
        parser.error("output directory is not empty; choose a new path to preserve prior records")
    if args.initial_state is not None:
        cfg.simulation["initial_state"] = args.initial_state
    if args.goal is not None:
        cfg.simulation["goal"] = args.goal
    cfg.validate()
    scenarios = benchmark_scenarios(cfg) if args.suite else {"default": (cfg.simulation["initial_state"], cfg.simulation["goal"])}
    summaries = {}
    for name, (state, goal) in scenarios.items():
        case_cfg = deepcopy(cfg)
        case_cfg.simulation.update(initial_state=list(state), goal=list(goal))
        case_cfg.validate()
        result = simulate(case_cfg, on_step=LiveViewer(case_cfg) if args.live else None)
        directory = output / name
        save_result(result, case_cfg, directory)
        save_plots(result, case_cfg, directory, animate=args.animate and name == "default")
        summaries[name] = result.summary
        print(f"{name}: reached={result.summary['reached']}, steps={result.summary['steps']}, "
              f"distance={result.summary['final_distance']:.4f} m, speed={result.summary['final_speed']:.4f} m/s, "
              f"failures={result.summary['solver_failures']}", flush=True)
    (output / "suite_summary.json").write_text(json.dumps(summaries, indent=2), encoding="utf-8")
    print(f"Results: {output.resolve()}")
    # A partial run is preserved for diagnosis, but not reported as success.
    if not all(s["reached"] and s["solver_failures"] == 0 and s["max_constraint_violation"] <= cfg.solver["constraint_tolerance"] for s in summaries.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
