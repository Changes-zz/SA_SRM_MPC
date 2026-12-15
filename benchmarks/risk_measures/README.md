# Risk-measure benchmark

This benchmark compares five literature risk-measure baseline implementations with SA_SRM_MPC. Run commands from the repository root. The baseline solvers and canonical evaluation scripts are vendored here; the shared repository controller, ROS tools, map and runtime environment are still required.

```bash
python3 benchmarks/risk_measures/build_mpc_roots.py
python3 -m pytest -v benchmarks/risk_measures/tests/test_risk_baselines.py
python3 benchmarks/risk_measures/run_benchmark.py --help
```

With the required ROS, perception and repository runtime installations available, the following runs the sequential, resumable 30-trial occlusion design (including an eight-second post-goal hold):

```bash
python3 benchmarks/risk_measures/run_benchmark.py --part occlusion_standard
```

Use `--methods` and `--scenarios` for comma-separated subsets. Other parts require `--output`; standard runs the Exp 90 additional impaired seeds, stress runs the three stress scenarios, and audit runs the Groot timing repeat. Use a separate output directory for each experiment. Do not run multiple Gazebo processes against the same output; the runner takes an exclusive lock and refuses ambiguous recovery.

```bash
python3 benchmarks/risk_measures/analyze_benchmark.py --allow-missing-occlusion
python3 benchmarks/risk_measures/audit_results_storage.py
```

The analysis defaults to Exp 89–91 data and writes to `paper_results/risk_comparison/`; directory flags and `--out` select alternatives. Omit `--allow-missing-occlusion` to require all 30 occlusion trials. The audit only reads `results/` and writes its report in the publication directory.
