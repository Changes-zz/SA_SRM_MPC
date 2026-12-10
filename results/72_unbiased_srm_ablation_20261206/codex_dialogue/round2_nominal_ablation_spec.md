# Round 2 (of 3) Task Specification: Unbiased Paired 4-Variant SA-SRM Ablation — Nominal Block (Exp 72)

## 1. Objective

Run a **strictly unbiased, pre-declared, paired 4-variant ablation study** built on the verified isolated Experiment 71 baseline (`71_fixed`, which upgraded Stage B paired safety from `10/14 → 13/14` nominal and `1/4 → 3/4` hard impaired with `0` timeouts and `18/18` P95 `< 80 ms`), comparing:

1. `adaptive` — **SA-SRM** (adaptive $\theta(\sigma) \in [0, 5]$, $\sigma_{\mathrm{ref}} = 0.5$, $\lambda_R = 2.0$)
2. `theta0` — **Expected Loss** (`fixed_theta = 0.0`, $\lambda_R = 2.0$)
3. `theta5` — **Max Risk-Averse Static SRM** (`fixed_theta = 5.0`, $\lambda_R = 2.0$)
4. `no_srm` — **Chance-Constraints Only** ($\lambda_R = 0.0$)

Specifically, in Round 2 execute the **Nominal Block**: sequential unbiased seeds `seed_id ∈ {0, 1, 2, 3}` × all 3 interactive scenarios `{crossing, dual, mixed}` = **12 paired cells × 4 variants = 48 serial Gazebo trials** (skipping legacy zero-interaction `occlusion`, ZERO cherry-picking of seeds, ZERO selective retries). Compute unified post-hoc metrics and paired statistical tests (Wilcoxon + Holm + Bootstrap 95% CI + Wilson 95% CI) using the frozen Experiment 67 evaluators, and identify the clearest close-encounter bifurcation cells for Round 3's advisor-grade visualizations.

---

## 2. Context & Key Files

- Workspace root: `/home/changes/Research/SA_SRM_MPC`
- Output directory (NEW, isolated — write ALL scripts, configs, trials, tables, and reports here):
  `/home/changes/Research/SA_SRM_MPC/results/72_unbiased_srm_ablation_20261206/`
- Read-only code & configs to reuse (DO NOT MODIFY ANY OF THESE):
  - Isolated verified source: `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205/experiment_src/`
  - Source hash reference: `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205/frozen_source_sha256.json`
  - Base config: `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205/configs/71_fixed/`
  - Launch overlay & world: `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/{launch_overlay,scene1_rtf10.world}`
  - Frozen manifest & evaluators:
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/trials_manifest.json`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/posthoc_metrics.py`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/stats_analyze.py`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/protected_sha256.json`
  - Reference runners (for exact env/launch/session-lock conventions):
    - `/home/changes/Research/SA_SRM_MPC/results/69_ablation_probe_20261205/{prepare_probe.py,run_probe.py,check_configuration.py}`
    - `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205/{run_validation_71.py,collect_71.py,env.sh}`

---

## 3. Detailed Specification

### 3.1 Setup & Variant Configs (`prepare_72.py` + `check_config_72.py`)
1. Create 4 variant config directories under `72/configs/{adaptive,theta0,theta5,no_srm}/` copied from `71/configs/71_fixed/`, differing **ONLY** in `integration_config.yaml`'s `risk:` block:
   - `adaptive`: identical to `71/configs/71_fixed/integration_config.yaml` (`theta_min: 0.0`, `theta_max: 5.0`, `sigma_ref: 0.5`, `weight: 2.0`, no `fixed_theta`)
   - `theta0`: add `fixed_theta: 0.0` (keep `weight: 2.0`)
   - `theta5`: add `fixed_theta: 5.0` (keep `weight: 2.0`)
   - `no_srm`: set `weight: 0.0` (no `fixed_theta`)
   - All 4 variants share identical `config.yaml`, `prediction_config.yaml`, `lidar_config.yaml` (`segment_spacing: 0.40`, `max_static: 64`), and `solver.objective_scale_mode: status8_retry`.
2. Freeze `72/ablation_manifest_nominal.json` from `67/trials_manifest.json` filtering strictly:
   - `group == "nominal"`
   - `scenario in ("crossing", "dual", "mixed")`
   - `seed_id in (0, 1, 2, 3)`
   - Total = **12 cells × 4 variants = 48 trials**, ordered by `(seed_id, scenario, variant)` so all 4 variants for a given `(scenario, seed_id)` execute consecutively under matching system load.
   - Also write `72/ablation_manifest_impaired.json` (same 12 cells for `group == "impaired"`, ready for Round 3, NOT executed in Round 2).
3. Run `check_config_72.py` BEFORE launching Gazebo:
   - Verify all 230 protected mainline SHA-256 entries match `67/protected_sha256.json`.
   - Verify `71/experiment_src` matches `71/frozen_source_sha256.json`.
   - Run an in-memory smoke test with `ShadowEngine` / `IntegratedSolver` across all 4 configs on a synthetic moving obstacle state with identical RNG seed, proving:
     - MC samples are bit-identical across all 4 variants;
     - `adaptive` produces strictly non-constant `theta` in `(0, 5)` growing with horizon step `tau`;
     - `theta0` produces all `theta == 0.0`;
     - `theta5` produces all `theta == 5.0`;
     - `no_srm` produces `costs['risk'] == 0.0` (weighted risk contribution `== 0.0`) while keeping dynamic chance constraints active.
   - Write `72/preflight_passed.json`.

### 3.2 Serial Execution (`run_ablation_72.py`)
1. Require `72/preflight_passed.json` before starting.
2. Execute all 48 trials in `72/ablation_manifest_nominal.json` serially (`RTF=1.0`, `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, isolated `ROS_DOMAIN_ID` & `GAZEBO_MASTER_URI` via `allocate(72/session_locks)`, `PYTHONPATH` explicitly pointing to `71/experiment_src` first and verified via import check just like `67/run_suite.py` lines 41–43).
3. Support `--manifest` (default `ablation_manifest_nominal.json`) and `--resume` (never overwriting completed trials).
4. Keep `max_wall_seconds = 90` (same as 67/69/71). After each trial, immediately run frozen `evaluate_wall_dynamic.py` and `67/posthoc_metrics.py`, append receipt to `72/trial_execution_nominal.jsonl` with `fsync`.
5. Never selectively rerun failed/unsafe/timeout trials; retain 100% of raw traces (`controller.jsonl`, `recording.jsonl`, `summary.json`, `posthoc_metrics.json`, `trial.json`, `trial_spec.json`).
6. Ensure clean process teardown after completion and write `72/cleanup_nominal.json` confirming zero lingering Gazebo/ROS experiment processes.

### 3.3 Collection & Statistical Analysis (`collect_72.py`)
1. Aggregate all 48 trials into:
   - `72/canonical_rows_nominal.json` (exact schema required by `67/stats_analyze.py`, setting `config_name` to the variant name: `adaptive`, `theta0`, `theta5`, `no_srm`)
   - `72/trial_metrics_nominal.csv` (all 48 trials including `status8_above_floor`, `status8_breached`, `static_solve_budget_count`, `retry_triggered_count`, `speed_limit_clamped_count`, `static_capacity_omitted_max`, `worker_p95_ms`, `worker_max_ms`, `acceptance_fraction`, `raw_slsqp_success_fraction`, `rtf`)
   - `72/paired_deltas_nominal.csv` (exact `(scenario, group, seed_id)` deltas for `theta0 - adaptive`, `theta5 - adaptive`, `no_srm - adaptive`)
2. Run frozen `67/stats_analyze.py`:
   ```bash
   python3 /home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/stats_analyze.py \
     --rows 72/canonical_rows_nominal.json \
     --output-dir 72/stats_nominal \
     --baseline adaptive
   ```
   producing `72/stats_nominal/statistical_summary.{json,csv}` (and paired Wilcoxon + Holm + Bootstrap 95% CI + win/tie/loss).
3. Write a concise, evidence-first `72/REPORT_NOMINAL.md` containing:
   - **Pre-flight & Integrity Verification** (230 protected hashes, 71 source hashes, 48/48 trace/truth validity, 0 orphaned processes).
   - **Overall & Per-Scenario Summary Table** for all 4 variants (`safe_arrival` + Wilson 95% CI, `min_circle_gap_m` median/IQR/worst, `posthoc_risk_peak`, `posthoc_risk_integral`, `arrival_s`, `time_penalized_s`, `path_length_m`, `worker_p95_ms`, `acceptance_fraction`, `status8_above/breached`).
   - **Paired Statistical Comparison Table** vs `adaptive` (`theta0`, `theta5`, `no_srm`: paired median/mean delta, Bootstrap 95% CI, Wilcoxon p, Holm p, win/tie/loss) — reporting honestly without overclaiming significance if `p >= 0.05`.
   - **Bifurcation Spotlight**: Identify the top 3 `(scenario, seed_id)` cells where all/most variants safely arrived AND exhibited clear behavioral separation in `min_circle_gap_m`, `posthoc_risk_peak`, or path trajectory — listing their exact CPA timestamps so Round 3 can plot CPA-aligned curves and decision-moment keyframes directly.

---

## 4. Constraints & Non-Goals

- **HARD ISOLATION**: Write ONLY inside `/home/changes/Research/SA_SRM_MPC/results/72_unbiased_srm_ablation_20261206/`. Do NOT modify any file in mainline, `results/67*..71*`, or any task-spec formula.
- **QUOTA EFFICIENCY**: Keep scripts concise and clean. Do NOT write plotting code in Round 2 (that belongs to Round 3). Run the 48-trial suite in a single `run_ablation_72.py` invocation so minimal Codex tool turns are consumed.
- **SCIENTIFIC HONESTY**: Zero cherry-picking, zero selective retries, zero fabricated significance. Report any unsafe/timeout/regression trial verbatim.

---

## 5. Verification Commands

```bash
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source /home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash

cd /home/changes/Research/SA_SRM_MPC/results/72_unbiased_srm_ablation_20261206
python3 prepare_72.py
python3 check_config_72.py
python3 run_ablation_72.py --manifest ablation_manifest_nominal.json
python3 collect_72.py --group nominal
git -C /home/changes/Research/SA_SRM_MPC status -s
```

---

## 6. Acceptance Criteria

1. `check_config_72.py` passes 100% (230 protected hashes unchanged, `71/experiment_src` hash matches, 4-variant smoke test confirms exact `theta` and `lambda_R` semantics with identical MC samples).
2. All **48/48** nominal trials complete serially with valid `controller.jsonl`, `recording.jsonl`, `summary.json`, and `posthoc_metrics.json`, zero validity errors, and zero orphaned processes.
3. Frozen `67/stats_analyze.py` runs cleanly on `72/canonical_rows_nominal.json` and produces full paired statistical tables (`adaptive` vs `theta0`, `theta5`, `no_srm`).
4. `72/REPORT_NOMINAL.md` summarizes all 48 trials honestly and flags the top 3 close-encounter cells + CPA timestamps for Round 3's `impaired` block and advisor-grade visualizations.
