"""Final Stage 1-5 audit and ONLY the two requested controlled comparisons."""
import argparse
import hashlib
import json
from pathlib import Path
import traceback
import yaml
import numpy as np
from integration.settings import load_config
from integration.simulation import save_run
from final_validation.audit import write_json, check_manifest, test_status, reverify_archive, independent_case_audit
from final_validation.experiment import run_variant, metric_summary, pair_fairness
from final_validation.plots import diagnostics, write_csv, comparison_figures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--tests", type=Path, required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("final_validation_config.yaml"))
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    if (output/"protocol.json").exists():
        parser.error("comparison output already contains a protocol; use a new output directory")
    protocol = yaml.safe_load(args.config.read_text())
    cfg = load_config(root/protocol["integration_config"])
    assert protocol["variants"] == ["full", "lambda_zero", "fixed_theta"]
    assert protocol["scenarios"] == ["crossing", "moving_ahead"]
    assert cfg["risk"]["theta_min"] <= protocol["fixed_theta"] <= cfg["risk"]["theta_max"]
    report = {"passed": False, "errors": [], "scope": "minimal mechanism checks; not a superiority requirement"}
    try:
        status = test_status(args.tests)
        assert status["passed"] and status["tests"] >= 158, "unit/regression tests failed"
        protected = check_manifest(root, args.manifest)
        assert protected["passed"], protected
        archive_summary = output/"archive_audit/summary.json"
        if not archive_summary.exists():
            write_json(archive_summary, reverify_archive(root, output, args.tests))
        assert json.loads(archive_summary.read_text())["passed"]
        write_json(output/"protocol.json", {**protocol, "measurement_seed": cfg["simulation"]["measurement_seed"],
                  "sampling_seed": cfg["simulation"]["sampling_seed"],
                  "safety_unchanged": True, "note": "fixed theta replaces only theta and rank weights; lambda_zero keeps risk evaluation and all safety constraints"})
        summaries, audits, fairness = {}, {}, {}
        for scene_name in protocol["scenarios"]:
            runs, configs = {}, {}
            scene = cfg["scenarios"][scene_name]
            for variant in protocol["variants"]:
                run, trial, elapsed = run_variant(cfg, scene, variant, protocol["fixed_theta"])
                path = output/"comparisons"/scene_name/variant
                save_run(run, trial, scene, path)
                write_json(path/"experiment.json", {"variant": variant, "fixed_theta": protocol["fixed_theta"] if variant == "fixed_theta" else None,
                          "adapter": "final_validation.experiment.FixedThetaSolver" if variant == "fixed_theta" else "unmodified IntegratedSolver"})
                metrics = metric_summary(run, trial, elapsed)
                write_json(path/"metrics.json", metrics)
                audit = independent_case_audit(path, variant, protocol["fixed_theta"])
                write_json(path/"numerical_audit.json", audit)
                rows = diagnostics(run, trial, protocol["active_constraint_tolerance"])
                write_csv(path/"diagnostics.csv", rows)
                metrics["mean_active_constraint_fraction"] = float(np.mean([r["active_constraint_fraction"] for r in rows]))
                metrics["mean_weighted_risk_share_of_objective"] = float(np.mean([r["weighted_risk_cost"]/max(rec["objective"], 1e-15) for r, rec in zip(rows, run.records)]))
                metrics["theta_min"] = float(run.arrays["theta"].min())
                metrics["theta_max"] = float(run.arrays["theta"].max())
                metrics["theta_mean"] = float(run.arrays["theta"].mean())
                write_json(path/"metrics.json", metrics)
                key = f"{scene_name}/{variant}"
                summaries[key], audits[key] = metrics, audit
                runs[variant], configs[variant] = run, trial
                print(key, json.dumps(metrics, ensure_ascii=False), flush=True)
                # A failed full-arm stage gate stops subsequent experiments.
                # Control-arm behavior is the result being measured, not an
                # excuse to retune it or discard a failed arrival.
                if variant == "full":
                    assert metrics["reached"] and not metrics["collision"], "full algorithm failed arrival/safety gate"
                    assert metrics["failure_fraction"] <= cfg["validation"]["max_failure_fraction"]
                    assert metrics["max_constraint_violation"] <= cfg["solver"]["constraint_tolerance"]
                    assert max(metrics["acceleration_sign_reversal_fraction"], metrics["yaw_sign_reversal_fraction"]) <= cfg["validation"]["max_sign_reversal_fraction"]
                    assert metrics["solve_mean_seconds"] <= cfg["validation"]["solve_mean_limit_seconds"], "full-arm average solve budget"
                    assert metrics["pipeline_average_seconds"] <= cfg["validation"]["solve_mean_limit_seconds"], "full-arm average pipeline budget"
                    assert metrics["solve_p95_seconds"] <= cfg["validation"]["solve_p95_limit_seconds"], "full-arm P95 solve budget"
            for variant in ("lambda_zero", "fixed_theta"):
                fairness[f"{scene_name}/{variant}"] = pair_fairness(runs["full"], runs[variant], variant, configs["full"], configs[variant])
            comparison_figures(scene_name, runs, configs, output)
        write_json(output/"metrics.json", summaries)
        write_json(output/"fairness.json", fairness)
        write_json(output/"numerical_audits.json", audits)
        write_csv(output/"metrics.csv", [{"scene": key.split('/')[0], "variant": key.split('/')[1], **metrics} for key, metrics in summaries.items()])
        protected = check_manifest(root, args.manifest)
        assert protected["passed"], protected
        sources = [root/"final_validate.py", root/"final_validation_config.yaml", *sorted((root/"final_validation").glob("*.py")), root/"tests/test_final_validation.py"]
        write_json(output/"validation_provenance.json", {"sources_sha256": {str(p.relative_to(root)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
                  "tests": str(args.tests.resolve()), "tests_sha256": hashlib.sha256(args.tests.read_bytes()).hexdigest()})
        report.update(passed=True, tests=status, preservation=protected, case_count=len(summaries),
                      fairness_checks=len(fairness), numerical_checks_passed=all(a["passed"] for a in audits.values()))
    except Exception as exc:
        report["errors"].append(f"{type(exc).__name__}: {exc}")
        (output/"failure_traceback.txt").write_text(traceback.format_exc(), encoding="utf-8")
        write_json(output/"final_gate.json", report)
        print(json.dumps(report, ensure_ascii=False), flush=True)
        return 1
    write_json(output/"final_gate.json", report)
    print(json.dumps(report, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
