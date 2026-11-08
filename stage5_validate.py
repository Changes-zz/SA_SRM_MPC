"""Stage 5 gate runner. Requires a passed Stage 4 and fixed prior sources."""
import argparse
from copy import deepcopy
from contextlib import redirect_stdout
import hashlib
import io
import json
from pathlib import Path
from time import perf_counter
import yaml
import numpy as np
from integration.settings import load_config
from integration.simulation import run_simulation, save_run
from tools.verify_stage4_results import verify as numerical_verify


def check_manifest(root, path):
    manifest = json.loads(path.read_text())
    for name, expected in manifest.items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"protected file changed: {name}")
    return len(manifest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("stage5_config.yaml"))
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--tests", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    spec = yaml.safe_load(args.config.read_text())
    stage4 = root/spec["stage4_results"]
    previous_gate = json.loads((stage4/"stage4_gate.json").read_text())
    if not previous_gate["passed"]:
        parser.error("Stage 4 did not pass; Stage 5 must not run")
    protected = root/spec["preservation_manifest"]
    frozen = root/spec["stage4_frozen_manifest"]
    check_manifest(root, protected)
    check_manifest(root, frozen)
    output = args.output
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        parser.error("output must be new or empty")
    cfg = load_config(root/spec["integration_config"])
    summaries, performance, errors = {}, {}, []
    all_scenes = {name: cfg["scenarios"][case["scene"]] for name, case in spec["cases"].items()}
    for name, case in spec["cases"].items():
        trial = deepcopy(cfg)
        scene = all_scenes[name]
        trial["scenarios"] = deepcopy(all_scenes)
        trial["simulation"]["measurement_seed"] = case["measurement_seed"]
        trial["simulation"]["sampling_seed"] = case["sampling_seed"]
        start = perf_counter()
        run = run_simulation(trial, scene)
        elapsed = perf_counter()-start
        save_run(run, trial, scene, output/name)
        summaries[name] = run.summary
        performance[name] = {"pipeline_wall_seconds": elapsed,
                             "pipeline_average_seconds": elapsed/max(run.summary["steps"], 1),
                             "solve_mean_seconds": run.summary["solve_mean_seconds"],
                             "solve_p95_seconds": run.summary["solve_p95_seconds"]}
        print(name, json.dumps(run.summary), flush=True)
    (output/"suite_summary.json").write_text(json.dumps(summaries, indent=2), encoding="utf-8")
    (output/"performance.json").write_text(json.dumps(performance, indent=2), encoding="utf-8")
    buffer = io.StringIO()
    with redirect_stdout(buffer):
        numerical_passed = numerical_verify(output, args.tests, protected)
    numerical_report = json.loads((output/"stage4_gate.json").read_text())
    numerical_report["stage"] = 5
    (output/"numerical_verification.json").write_text(json.dumps(numerical_report, indent=2), encoding="utf-8")
    (output/"stage4_gate.json").unlink() # this new temporary audit file belongs to Stage 5 only
    (output/"numerical_output.txt").write_text(buffer.getvalue(), encoding="utf-8")
    if not numerical_passed:
        errors.extend(numerical_report["errors"])
    repeat_error = 0.
    with np.load(stage4/"crossing"/"closed_loop.npz") as a, np.load(output/"crossing_repeat"/"closed_loop.npz") as b:
        for key in ("states", "controls", "robot_plans", "planned_controls", "samples", "weights", "risks", "slack", "estimates", "obstacle_covariances"):
            if a[key].shape != b[key].shape:
                errors.append(f"repeat shape differs: {key}")
                continue
            error = float(np.max(np.abs(a[key]-b[key]))) if a[key].size else 0.
            repeat_error = max(repeat_error, error)
            if error > cfg["validation"]["algebra_tolerance"]:
                errors.append(f"repeat mismatch: {key}, error={error}")
    for name, times in performance.items():
        if times["solve_mean_seconds"] > cfg["validation"]["solve_mean_limit_seconds"]:
            errors.append(f"{name}: mean solve-time budget exceeded")
        if times["pipeline_average_seconds"] > cfg["validation"]["solve_mean_limit_seconds"]:
            errors.append(f"{name}: complete pipeline average budget exceeded")
        if times["solve_p95_seconds"] > cfg["validation"]["solve_p95_limit_seconds"]:
            errors.append(f"{name}: p95 solve-time budget exceeded")
    original_count, stage4_count = check_manifest(root, protected), check_manifest(root, frozen)
    report = {"stage": 5, "passed": not errors, "errors": errors, "scenarios": summaries,
              "repeat_maximum_error": repeat_error, "original_files_unchanged": original_count,
              "stage4_files_unchanged": stage4_count, "performance": performance,
              "performance_scope": "mean full pipeline <=0.1s, p95 solve <=0.25s; no hard real-time guarantee"}
    (output/"stage5_gate.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("Stage 5 passed:", report["passed"], "errors:", errors, flush=True)
    if errors:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
