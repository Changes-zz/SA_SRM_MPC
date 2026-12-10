# Round 1 (of 3) Task Specification: Refine Fix 1 to `status8_scaled_retry` & Execute Exp 71 Stage A + Stage B (18 Gazebo Trials)

## 1. Objective

Complete Experiment 71 (`results/71_isolated_engineering_fixes_20261205/`) cleanly without redoing the already-passing Fix 2 (wall cover + slow-track dedup) and Fix 3 (minor speed-limit clamp):

1. **Refine Fix 1 in `71/experiment_src/integration/solver.py` to `status8_scaled_retry`**:
   - Exp 71's first Stage A run proved why unconditional scaling failed clean controls: on all 10 clean frames, unscaled SLSQP (`none`) ALREADY converged to `status = 0` in `4–32 ms` (`5–17` iterations), whereas scaling unconditionally + dividing `ftol` by `1000` forced `55` iterations (`status = 9`) and doubled wall time on clean frames.
   - Meanwhile, on all 8 witnessed feasible `status = 8` onset frames, unscaled SLSQP aborted rapidly in `9–35 ms` (`7–17` iterations) — leaving plenty of budget inside the `76.5–85 ms` window for a **targeted positive-scaled retry ONLY when unscaled SLSQP fails with `status == 8` and `!raw_usable`**!
   - By invoking positive objective scaling **exclusively on `status == 8` retry** (with constant `scale` and sensible `retry_ftol` that does NOT over-tighten to `1e-11`), we get:
     - **Zero overhead and zero regression on 100% of clean frames** (`10/10` identical `status=0`, identical objective, `0 ms` extra latency);
     - **`0/8` `status=8` and `8/8` guarded safe acceptance** on the 8 witnessed feasible onset frames;
     - **`2/2` certified infeasible frames still rejected**!
2. **Pass Stage A 100% & Write `71/gates_passed.json`**.
3. **Execute Stage B**: Run the already pre-declared **18-trial Gazebo closed-loop validation** (`71/run_validation_71.py`) and collect paired comparison metrics vs Experiments 67 & 69 into `71/REPORT.md`.

---

## 2. Context & Key Files

- Working directory: `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205`
- Already implemented and passing in `71/` (KEEP INTACT — do not rewrite from scratch!):
  - Fix 2a (`segment_spacing: 0.40`, `max_static: 64`) & Fix 2b (slow active track short-chord dedup in `71/experiment_src/sa_srm_mpc_ros/lidar_scene_policy.py`) — already passed 2,814-scan geometry audit (`static_capacity_omitted = 0`, `crossing/03:162` gap `+0.271 m`, `mixed/08:219` deduped, offline P95 `78.09 ms`).
  - Fix 3 (`clamp_minor_speed_limit` in `71/experiment_src/sa_srm_mpc_ros/{core.py, node.py}`) — already passed 300 ROS tests + 14 adversarial tests.
  - Existing scripts in `71/`: `prepare_71.py`, `offline_fix_audit.py`, `test_round2_fixes.py`, `run_validation_71.py`, `collect_71.py`, `validation_manifest.json`, `env.sh`.
- Files to update ONLY inside `results/71_isolated_engineering_fixes_20261205/`:
  - `71/experiment_src/integration/solver.py`
  - `71/configs/71_fixed/integration_config.yaml`
  - `71/offline_fix_audit.py` & `71/test_round2_fixes.py` (add `status8_scaled_retry` mode & unit tests)
  - Regenerated artifacts: `71/fixes_vs_67.patch`, `71/frozen_source_sha256.json`, `71/status8_before_after.json`, `71/gates_passed.json`, `71/trials/*`, `71/trial_metrics.{csv,json}`, `71/paired_comparison_vs_67_69.csv`, `71/REPORT.md`.

---

## 3. Detailed Specification

### 3.1 Fix 1 Refinement: `status8_scaled_retry` (`71/experiment_src/integration/solver.py`)
1. Support `solver.objective_scale_mode: status8_retry` in `71/experiment_src/integration/solver.py` (and enable it in `71/configs/71_fixed/integration_config.yaml`).
2. Exact control flow inside `IntegratedSolver.solve(...)`:
   - **First pass (normal unscaled SLSQP)**: Run `minimize(...)` with `scale = 1.0` and `ftol = solve_ftol` — **byte-identical to baseline 58 on every frame where SLSQP does not hit `status == 8`!**
   - **Targeted Scaled Retry (triggers ONLY when `mode == 'status8_retry'` AND `status == 8` AND `not raw_usable`)**:
     - Check remaining time budget first (if `online_budget` / internal budget is set and remaining time `< 0.015 s`, skip retry cleanly so budget is never violated).
     - Compute constant positive scale ONCE for the retry from `seed_value`:
       `scale = max(1.0, min(1e6, max(abs(seed_value['objective']), float(np.linalg.norm(seed_value['gradient']))) / target))` (with default `target = 100.0`, or test `fixed = 1000.0` vs `auto` in `offline_fix_audit.py`).
     - **CRITICAL `ftol` rule**: Do NOT divide `solve_ftol` down to `1e-11` (which caused 55-iteration `status=9` bloat!). Use `retry_ftol = solve_ftol` (or `max(1e-5, solve_ftol / min(scale, 10.0))` — verify in `offline_fix_audit.py` which converges fastest with zero guard regression!).
     - Start retry from `x0` (and keep `evaluate_for_solver` updating `best` in **original unscaled units** so any guarded lower-objective iterate is retained; if `StaticSolveBudgetExceeded` fires during retry, cleanly fall back to `best` as `budget_candidate` if `best is not None`).
     - After retry returns, scale `raw.fun = float(raw.fun) * scale`, re-evaluate `raw_value`, `raw_violation`, `physical`, `raw_usable` in **original unscaled units**, and pass through the exact same repair & guard pipeline (`guarded_candidate`, `static_hard_floor_guard`, `static_segment_guard`, `first_step_mean_gap_guard`, `first_step_slack_guard`).
   - All relative cost weights, task-spec formulas (`KF`, `Random Loss`, `sigma -> theta`, `SRM`, `MPC objective`, `chance constraint`), and safety guards remain 100% unchanged!

### 3.2 Stage A Gate Criteria (Revised to Match Physical Reality)
Re-run `offline_fix_audit.py` on all 21 Exp 70 frames (8 witnessed feasible `status=8` onset, 10 clean `status=0` controls, 2 certified infeasible, 1 recovery):
1. **Feasible onset frames (8/8)**:
   - `status == 8` eliminated: **`0/8`** (`status != 8` after retry);
   - **`8/8` `accepted == True`** with **returned violation `<= 1e-6`** and passing all production guards (report `raw_guard` transparently too — e.g. noting `mixed/08:146`'s `0.11 mm` chord residual handled by existing guarded incumbent!).
2. **Clean control frames (10/10)**:
   - **`10/10` `status == 0`**, **`10/10` `accepted == True`**, **`10/10` identical objective** (within `1e-8`), and **zero retry invocations (`retry_count == 0`)** so latency is unaffected!
3. **Certified infeasible frames (2/2)**:
   - **`2/2` `accepted == False`** (still strictly rejected!).
4. **Geometry, continuity & regressions**:
   - Re-confirm 2,814-scan geometry audit (`static_capacity_omitted == 0`, 100% enclosure), all 230 protected SHA-256 hashes unchanged, and all pytest suites (`264 + 300 + >=16` tests including new `status8_retry` tests) 100% PASS.
5. Write `71/gates_passed.json`, update `71/fixes_vs_67.patch` and `71/frozen_source_sha256.json`.

### 3.3 Stage B: Execute Pre-Declared 18-Trial Gazebo Closed-Loop Suite
Once `71/gates_passed.json` is written:
1. Run `python3 run_validation_71.py` (using the already frozen `71/validation_manifest.json`: 12 hard/failure seeds across `nominal` + `impaired` + 6 clean nominal controls = **18 trials total**, serial execution, `RTF=1.0`, `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, no selective retries!).
2. Run `python3 collect_71.py` to compute:
   - Per-trial metrics (`71/trial_metrics.csv`, `71/trial_metrics.json`) using exact frozen `67/posthoc_metrics.py` + `evaluate_wall_dynamic.py`, PLUS per-trial `status8_above_floor`, `status8_breached`, `static_solve_budget_count`, `static_capacity_omitted_max`, `retry_triggered_count`, `speed_limit_clamped_count`, `worker_p95_ms`, `worker_max_ms`, `acceptance_fraction`, `raw_slsqp_success_fraction`, `rtf`.
   - Side-by-side paired comparison vs 67 (nominal) and 69 (impaired adaptive): `71/paired_comparison_vs_67_69.csv`.
3. Verify zero lingering Gazebo/ROS processes (`cleanup.json`), zero modifications to protected mainline files (230 SHA-256 entries), and update `71/REPORT.md` with:
   - Stage A summary table;
   - Complete 18-trial Stage B results table + paired delta vs 67/69;
   - Honest diagnosis of ANY remaining unsafe/timeout/slow trial (if any occur);
   - Explicit **Round 2 (Exp 72 Unbiased Ablation) Go/No-Go recommendation**.

---

## 4. Constraints & Non-Goals

- **STRICT ISOLATION**: Edit ONLY files inside `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205/`. Zero edits to tracked mainline files, zero edits to `results/67*..70*`.
- **ZERO FORMULA CHANGES**: Keep KF, Random Loss, `sigma -> theta`, SRM, MPC relative weights, and chance constraints 100% untouched.
- **QUOTA EFFICIENCY**: Reuse existing `71/` code and artifacts cleanly — do NOT rewrite passing scripts unnecessarily or run redundant multi-repetition sweeps once deterministic correctness is verified.
- **HONESTY**: Never rerun failed Gazebo trials selectively; retain and report all 18 outcomes verbatim.

---

## 5. Verification Commands

```bash
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source /home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash

cd /home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205
source env.sh
python3 offline_fix_audit.py
PYTHONPATH="$PWD/experiment_src:/home/changes/Research/SA_SRM_MPC" python3 -m pytest -q test_round2_fixes.py
PYTHONPATH="$PWD/experiment_src:/home/changes/Research/SA_SRM_MPC" python3 -m pytest -q /home/changes/Research/SA_SRM_MPC/tests
PYTHONPATH="$PWD/experiment_src:/home/changes/Research/SA_SRM_MPC" /usr/bin/python3 -m pytest -q /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/test
python3 run_validation_71.py
python3 collect_71.py
git -C /home/changes/Research/SA_SRM_MPC status -s
```

---

## 6. Acceptance Criteria

1. Stage A passes 100% (`0/8` `status=8` & `8/8` safe guarded acceptance on feasible onset frames; `10/10` identical `status=0` with `0` retries on clean controls; `2/2` rejection on infeasible frames; `static_capacity_omitted == 0`; all regression & adversarial tests PASS; 230 protected SHA-256 hashes unchanged).
2. Stage B completes **18/18** Gazebo trials with valid `recording.jsonl`, `controller.jsonl`, `summary.json`, and `posthoc_metrics.json` (zero validity errors, zero orphaned processes).
3. `71/REPORT.md` and `71/paired_comparison_vs_67_69.csv` clearly quantify before-vs-after improvement across all 18 paired seeds and give an unambiguous Go/No-Go verdict for Round 2 (Exp 72 Unbiased 4-Variant Paired Ablation).
