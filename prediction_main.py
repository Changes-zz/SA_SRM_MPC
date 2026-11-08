"""Run Stage 2 independently: python3 prediction_main.py --suite."""
import argparse
from copy import deepcopy
import csv
from datetime import datetime
import json
import os
from pathlib import Path
from zoneinfo import ZoneInfo

from prediction.settings import PredictionConfig
from prediction.experiment import run_experiment, save_run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--suite", action="store_true", help="Run measurement/process noise sensitivity grid")
    args = parser.parse_args()
    config = PredictionConfig.load(args.config)
    output = args.output or Path(__file__).with_name("results") / datetime.now(ZoneInfo("Asia/Shanghai")).strftime("stage2_%Y%m%d_%H%M%S")
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        parser.error("output must be a new or empty directory; preserve prior records")
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/sa_srm_mpc_matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    from visualization.prediction_plots import save_prediction_plots, save_noise_comparison
    cases = {"default": deepcopy(config)}
    if args.suite:
        for r in config.validation["measurement_stds"]:
            for q in config.validation["acceleration_stds"]:
                if r == config.filter["measurement_std"] and q == config.filter["acceleration_std"]:
                    continue
                case = deepcopy(config)
                case.filter.update(measurement_std=r, acceleration_std=q)
                name = f"rstd_{r:g}_astd_{q:g}".replace(".", "p")
                cases[name] = case
    summaries = {}
    for name, cfg in cases.items():
        run = run_experiment(cfg)
        save_run(run, cfg, output / name)
        save_prediction_plots(run, cfg, output / name)
        summaries[name] = run.summary
        print(f"{name}: passed={run.summary['passed']}, "
              f"measurement RMSE={run.summary['measurement_position_rmse']:.5f} m, "
              f"KF position RMSE={run.summary['estimated_position_rmse']:.5f} m, "
              f"velocity RMSE={run.summary['estimated_velocity_rmse']:.5f} m/s", flush=True)
    (output / "suite_summary.json").write_text(json.dumps(summaries, indent=2, ensure_ascii=False), encoding="utf-8")
    fields = ["measurement_std", "filter_acceleration_std", "measurement_position_rmse", "estimated_position_rmse",
              "estimated_velocity_rmse", "last_step_horizon_position_rmse", "passed"]
    with (output / "comparison.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=["scenario", *fields])
        writer.writeheader()
        writer.writerows({"scenario": name, **{key: s[key] for key in fields}} for name, s in summaries.items())
    save_noise_comparison(summaries, config, output)
    lines = ["# Stage 2 独立预测验收", "", "RMSE 为二维向量的均方根范数，采用配置的预热期之后数据。真实障碍物始终严格匀速。", "",
        "| 场景 | 测量标准差 m | 滤波加速度标准差 m/s² | 测量位置 RMSE m | 估计位置 RMSE m | 速度 RMSE m/s | 末预测步位置 RMSE m | 通过 |",
        "|---|---:|---:|---:|---:|---:|---:|---|"]
    for name, s in summaries.items():
        lines.append(f"| {name} | {s['measurement_std']:g} | {s['filter_acceleration_std']:g} | "
                     f"{s['measurement_position_rmse']:.5f} | {s['estimated_position_rmse']:.5f} | "
                     f"{s['estimated_velocity_rmse']:.5f} | {s['last_step_horizon_position_rmse']:.5f} | {s['passed']} |")
    lines.extend(["", "数值核验：均值/协方差传播闭式表达、逐步 Gaussian conditioning、对称性与半正定性。",
                  "高 Q 在真实过程噪声为零时是模型失配试验，不应据此认为 Q 越大估计越好。"])
    (output / "acceptance.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"Results: {output.resolve()}")
    if not all(s["passed"] for s in summaries.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
