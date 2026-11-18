"""Small, reproducible timing/equivalence study; never overwrite old results.

The saved baseline package remains executable after integration is optimized.
Run prepare, baseline, then compare (only after editing integration).
"""
import argparse
from copy import deepcopy
import cProfile
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import platform
import pstats
import resource
import shutil
import sys
from time import perf_counter
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
import scipy
from integration import simulation, solver as current_solver
from integration.settings import load_config, serializable_config
from final_validation.experiment import metric_summary


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def frozen_module(output, variant):
    path = output/("baseline_source" if variant == "baseline" else "candidate_source")/"integration"
    name = "performance_frozen_"+variant
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, path/"__init__.py", submodule_search_locations=[str(path)])
        package = importlib.util.module_from_spec(spec)
        sys.modules[name] = package
        spec.loader.exec_module(package)
    return importlib.import_module(name+".solver")


def baseline_module(output):
    return frozen_module(output, "baseline")


def prepare(output):
    output.mkdir(parents=True, exist_ok=False)
    old = {str(p.relative_to(ROOT)): digest(p) for p in ROOT.rglob("*") if p.is_file()
           and output not in p.parents and not any(part in ("__pycache__", ".pytest_cache", ".git") for part in p.parts)}
    write_json(output/"preservation_manifest.json", old)
    target = output/"baseline_source"/"integration"
    target.mkdir(parents=True)
    for path in (ROOT/"integration").glob("*.py"):
        shutil.copy2(path, target/path.name)
    cfg = load_config()
    protocol = {"scenes": ["crossing", "moving_ahead"], "paired_repetitions": 3,
                "dt": cfg["model"]["dt"], "horizon": cfg["model"]["horizon"], "sample_count": cfg["model"]["sample_count"],
                "measurement_seed": cfg["simulation"]["measurement_seed"], "sampling_seed": cfg["simulation"]["sampling_seed"],
                "config": serializable_config(cfg), "numerical_atol": 1e-12, "numerical_rtol": 1e-12,
                "retention_gate": "all numerical checks pass; >=5% pooled mean improvement; no scene mean regression",
                "timing": "fresh solver/RNG per run, sequential same process, alternate order per repetition and scene; file I/O excluded",
                "scope": "two original scenes; no parameter tuning; no deadline guarantee"}
    write_json(output/"protocol.json", protocol)
    write_json(output/"environment.json", {"python": platform.python_version(), "numpy": np.__version__,
        "scipy": scipy.__version__, "platform": platform.platform(), "processor": platform.processor(),
        "cpu_count": os.cpu_count(), "thread_environment": {k: os.environ.get(k) for k in
            ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS")},
        "affinity": sorted(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else None})
    print("Prepared frozen baseline and predeclared protocol", flush=True)


def timing_metrics(run, pipeline, calls):
    seconds = np.array([r["solve_seconds"] for r in run.records])
    return {**metric_summary(run, load_config(), pipeline),
            "solve_p50_seconds": float(np.percentile(seconds, 50)),
            "solve_p99_seconds": float(np.percentile(seconds, 99)),
            "timeout_fraction": float(np.mean(seconds > .1)),
            "objective_calls_nfev": sum(c["nfev"] for c in calls),
            "objective_jacobian_calls_njev": sum(c["njev"] for c in calls),
            "minimize_wall_seconds": sum(c["wall_seconds"] for c in calls)}


def run_one(output, variant, scene, label, profiler=None):
    frozen = output/"candidate_source/integration/__init__.py"
    module = frozen_module(output, variant) if variant == "baseline" or frozen.exists() else current_solver
    cfg = load_config()
    protocol = json.loads((output/"protocol.json").read_text())
    assert serializable_config(cfg) == protocol["config"], "config changed after baseline declaration"
    calls = []
    minimize = module.minimize
    def measured_minimize(*args, **kwargs):
        start = perf_counter()
        result = minimize(*args, **kwargs)
        calls.append({"nfev": int(result.nfev), "njev": int(result.njev), "nit": int(result.nit),
                      "status": int(result.status), "wall_seconds": perf_counter()-start})
        return result
    usage = resource.getrusage(resource.RUSAGE_SELF)
    start_cpu = usage.ru_utime+usage.ru_stime
    with patch.object(simulation, "IntegratedSolver", module.IntegratedSolver), patch.object(module, "minimize", measured_minimize):
        start = perf_counter()
        if profiler is not None:
            profiler.enable()
        try:
            run = simulation.run_simulation(deepcopy(cfg), deepcopy(cfg["scenarios"][scene]))
        finally:
            if profiler is not None:
                profiler.disable()
        elapsed = perf_counter()-start
    usage = resource.getrusage(resource.RUSAGE_SELF)
    assert len(calls) == len(run.records)
    metrics = timing_metrics(run, elapsed, calls)
    metrics["pipeline_cpu_seconds"] = usage.ru_utime+usage.ru_stime-start_cpu
    destination = output/label/scene/variant
    if destination.exists():
        raise FileExistsError(destination)
    simulation.save_run(run, cfg, cfg["scenarios"][scene], destination)
    write_json(destination/"scipy_calls.json", calls)
    write_json(destination/"metrics.json", metrics)
    # save_run describes the host sources; this explicit adapter provenance
    # identifies the actual solver/evaluation used by the baseline factory.
    write_json(destination/"execution_adapter.json", {"variant": variant,
        "solver_source": str(Path(module.__file__).relative_to(ROOT)),
        "solver_sha256": digest(Path(module.__file__)),
        "evaluation_sha256": digest(Path(module.__file__).with_name("evaluation.py"))})
    print(f"{label} {scene} {variant}: {len(run.records)} cycles, mean {metrics['solve_mean_seconds']*1000:.3f} ms", flush=True)
    return run, metrics, calls


def profile_functions(profile, destination):
    profile.dump_stats(str(destination.with_suffix(".prof")))
    with destination.with_suffix(".txt").open("w") as stream:
        pstats.Stats(profile, stream=stream).strip_dirs().sort_stats("cumulative").print_stats(65)
    rows = []
    for (filename, line, name), (primitive, total, exclusive, cumulative, _) in pstats.Stats(profile).stats.items():
        if str(ROOT) in filename or name in ("minimize", "_minimize_slsqp"):
            rows.append({"file": filename, "line": line, "function": name, "primitive_calls": primitive,
                         "calls": total, "exclusive_seconds": exclusive, "cumulative_seconds": cumulative})
    write_json(destination.with_suffix(".json"), sorted(rows, key=lambda r: -r["cumulative_seconds"]))


def baseline(output):
    for scene in ("crossing", "moving_ahead"):
        run_one(output, "baseline", scene, "prechange")
    # Profiling is a separate measurement, never pooled with timing trials.
    profile = cProfile.Profile()
    for scene in ("crossing", "moving_ahead"):
        run_one(output, "baseline", scene, "profile_baseline", profile)
    profile_functions(profile, output/"profile_baseline")


def compare_runs(a, b, protocol):
    atol, rtol = protocol["numerical_atol"], protocol["numerical_rtol"]
    errors, exact = {}, True
    assert set(a.arrays) == set(b.arrays)
    for key in a.arrays:
        np.testing.assert_allclose(a.arrays[key], b.arrays[key], rtol=rtol, atol=atol, err_msg=key)
        same = np.array_equal(a.arrays[key], b.arrays[key])
        exact &= same
        errors[key] = float(np.max(np.abs(a.arrays[key]-b.arrays[key]))) if a.arrays[key].size else 0.
    assert len(a.records) == len(b.records)
    for x, y in zip(a.records, b.records):
        for key in x:
            if key == "solve_seconds":
                continue
            if isinstance(x[key], (int, float)) and not isinstance(x[key], bool):
                np.testing.assert_allclose(x[key], y[key], atol=atol, rtol=rtol, err_msg=key)
            else:
                assert x[key] == y[key], key
    assert a.summary["reached"] and b.summary["reached"]
    assert not a.summary["collision"] and not b.summary["collision"]
    return {"passed": True, "arrays_bitwise_equal": bool(exact), "maximum_array_errors": errors,
            "all_non_timing_record_fields_equal_within_tolerance": True}


def pooled(runs, calls):
    times = np.concatenate([np.array([r["solve_seconds"] for r in run.records]) for run in runs])
    return {"cycles": len(times), "mean_ms": float(times.mean()*1000),
        "p50_ms": float(np.percentile(times, 50)*1000), "p95_ms": float(np.percentile(times, 95)*1000),
        "p99_ms": float(np.percentile(times, 99)*1000), "max_ms": float(times.max()*1000),
        "over_100ms": int(np.sum(times > .1)), "timeout_fraction": float(np.mean(times > .1)),
        "nfev": sum(c["nfev"] for cc in calls for c in cc), "njev": sum(c["njev"] for cc in calls for c in cc),
        "iterations": sum(c["nit"] for cc in calls for c in cc),
        "accepted": sum(r["accepted"] for run in runs for r in run.records),
        "raw_success": sum(r["solver_success"] for run in runs for r in run.records)}


def compare(output):
    protocol = json.loads((output/"protocol.json").read_text())
    runs = {v: {scene: [] for scene in protocol["scenes"]} for v in ("baseline", "optimized")}
    calls = deepcopy(runs)
    equivalence = []
    for rep in range(protocol["paired_repetitions"]):
        for j, scene in enumerate(protocol["scenes"]):
            pair = {}
            order = ("baseline", "optimized") if (rep+j) % 2 == 0 else ("optimized", "baseline")
            for variant in order:
                run, _, count = run_one(output, variant, scene, f"paired_{rep+1}")
                pair[variant] = run
                runs[variant][scene].append(run)
                calls[variant][scene].append(count)
            try:
                check = compare_runs(pair["baseline"], pair["optimized"], protocol)
            except AssertionError as exc:
                write_json(output/"retention_gate.json", {"passed": False, "numerical_checks_passed": False,
                    "stopped_at": {"repetition": rep+1, "scene": scene}, "error": str(exc),
                    "required_action": "restore runtime source; do not continue later pairs"})
                raise
            equivalence.append({"repetition": rep+1, "scene": scene, "order": order, **check})
            write_json(output/"equivalence.json", equivalence)
    metrics = {}
    for variant in runs:
        metrics[variant] = {scene: pooled(runs[variant][scene], calls[variant][scene]) for scene in protocol["scenes"]}
        metrics[variant]["pooled"] = pooled([r for scene in protocol["scenes"] for r in runs[variant][scene]],
                                              [c for scene in protocol["scenes"] for c in calls[variant][scene]])
    improvement = 1-metrics["optimized"]["pooled"]["mean_ms"]/metrics["baseline"]["pooled"]["mean_ms"]
    no_scene_regression = all(metrics["optimized"][s]["mean_ms"] < metrics["baseline"][s]["mean_ms"] for s in protocol["scenes"])
    write_json(output/"performance_comparison.json", metrics)
    write_json(output/"retention_gate.json", {"passed": bool(improvement >= .05 and no_scene_regression),
        "pooled_mean_improvement_fraction": improvement, "no_scene_mean_regression": no_scene_regression,
        "numerical_checks_passed": True, "all_arrays_bitwise_equal": all(e["arrays_bitwise_equal"] for e in equivalence)})
    profile = cProfile.Profile()
    for scene in protocol["scenes"]:
        run_one(output, "optimized", scene, "profile_optimized", profile)
    profile_functions(profile, output/"profile_optimized")
    print(json.dumps(metrics, indent=2), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=("prepare", "baseline", "compare"))
    parser.add_argument("--output", type=Path, default=ROOT/"results/performance_optimization_20261113")
    args = parser.parse_args()
    globals()[args.phase](args.output.resolve())
