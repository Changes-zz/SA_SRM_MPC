# Round 2 Task Specification: Isolated Engineering Fixes & Closed-Loop Verification (Exp 71)

## 1. Objective

Implement and rigorously validate the **three non-formula engineering fixes** proved by Experiment 70 (`results/70_deep_onset_and_gradient_audit_20261205/REPORT.md`) inside a **fully isolated experiment copy** (`results/71_isolated_engineering_fixes_20261205/`), without modifying ANY protected mainline file or ANY task-specification algorithm formula:

1. **Fix 1 — Positive Objective Scaling inside SLSQP** (`integration/solver.py`):
   Eliminate the `status=8` ("Positive directional derivative for linesearch") collapse caused by 3–5 orders-of-magnitude gradient imbalance (`||grad_slack|| ~ 70,355` vs `||grad_goal|| ~ 24`, `||grad_risk|| ~ 11`) while preserving exact mathematical equivalence of the optimization problem, original units for all guards/ranking/logging, and zero latency regression on clean frames.
2. **Fix 2 — Static Geometry Source Corrections** (`lidar_obstacle_bridge.py`, `lidar_scene_policy.py`, `lidar_config.yaml`):
   - **2a (Tighter Wall Segment Cover)**: Reduce wall segment discretization radius inflation (`segment_spacing = 1.0 → tighter cover`) while raising `max_static` so **ZERO wall geometry is dropped** (`static_capacity_omitted == 0`) and every segment point remains 100% enclosed by emitted discs — eliminating the `crossing/03` self-sustaining deadlock (perceived gap `-0.032 m` when true wall gap is `+0.470 m`) and the `mixed/08` early wall stop.
   - **2b (Slow Active Dynamic-Track Short-Chord Deduplication)**: Deduplicate short scan chords completely enclosed inside a freshly observed, `active` dynamic track even when its speed temporarily dips below `0.12 m/s` during turnaround (`mixed/08 plan 219`: `v = 0.041 m/s`, `r = 0.067 m` fragment), while strictly protecting real walls and distinct nearby static cylinders (`r3_static`).
3. **Fix 3 — Non-Destructive Minor Speed-Limit Reduction in Supervisor** (`node.py`, `core.py`):
   Prevent `on_scene()` from wiping `self.state = None`, invalidating an active validated escape plan, and issuing an instantaneous `v = 0` stop when the occlusion speed limit drops slightly (`0.28 → 0.25 m/s`) without any newly appearing dynamic obstacle ID — addressing the mid-escape interruption observed immediately before the hard-gap breaches in both `dual/02` (`t = 12.889 s`) and `dual/06` (`t = 23.084 s`).

Verify all three fixes through:
- **Stage A (Offline Mathematical, Perception & Replay Gates)**: Exp 70's 19-frame `status=8` matrix, raw-scan replays on `crossing/03`, `mixed/08`, `dual/02`, `dual/06`, plus full unit/regression suites.
- **Stage B (Gazebo Closed-Loop Validation on Frozen 67 Manifest)**: Pre-declared **18-trial** paired-seed suite (12 hard/failure seeds across `nominal` + `impaired`, plus 6 clean nominal controls), evaluated with the exact frozen `67/posthoc_metrics.py` and compared side-by-side against `67` and `69`.

---

## 2. Context & Key Files

- Workspace root: `/home/changes/Research/SA_SRM_MPC`
- Output directory (NEW, isolated — create ALL scripts, modified experiment copies, configs, tests, trials, and reports here):
  `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205/`
- Reference sources to copy into `results/71_isolated_engineering_fixes_20261205/` (READ-ONLY originals — NEVER edit in place):
  - Frozen 67 experiment source: `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/experiment_src/`
  - Frozen 67 baseline configs: `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/configs/58_baseline/`
  - Frozen 67 manifest & evaluator:
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/trials_manifest.json`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/posthoc_metrics.py`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/run_suite.py`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/launch_overlay/`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/scene1_rtf10.world`
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/protected_sha256.json`
  - Exp 70 forensics artifacts (for offline replay verification):
    - `/home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205/REPORT.md`
    - `/home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205/status8_audit.json`
    - `/home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205/onset_timelines.json`
  - Historical 67 & 69 metrics for side-by-side comparison:
    - `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/trial_metrics.csv`
    - `/home/changes/Research/SA_SRM_MPC/results/69_ablation_probe_20261205/completed_metrics.csv`
- Mainline regression tests (READ-ONLY; run against `71/experiment_src` via `PYTHONPATH`):
  - `/home/changes/Research/SA_SRM_MPC/tests/`
  - `/home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/test/`

---

## 3. Detailed Specification

### 3.1 Isolated Workspace Setup (`prepare_71.py`)
1. Copy `67/experiment_src` → `71/experiment_src`, `67/configs/58_baseline` → `71/configs/71_fixed`, and `67/launch_overlay` → `71/launch_overlay` (or reuse `67/launch_overlay` read-only if path-independent; verify exact `PYTHONPATH` import resolution before running Gazebo, identical to `67/run_suite.py` line 41–43).
2. Snapshot SHA-256 of `67/protected_sha256.json` (230 entries) and `71/experiment_src` (after fixes) into `71/frozen_source_sha256.json`, plus save a clean unified diff `71/fixes_vs_67.patch` between `67/experiment_src`+`configs/58_baseline` and `71/experiment_src`+`configs/71_fixed` so every single changed line is auditable.

### 3.2 Fix 1: Positive Objective Scaling inside SLSQP (`71/experiment_src/integration/solver.py` + `71/configs/71_fixed/integration_config.yaml`)
1. Add an opt-in solver config option (defaulting cleanly so existing callers/tests without it remain backward-compatible, enabled in `71/configs/71_fixed/integration_config.yaml`):
   - `solver.objective_scale_mode`: `'none' | 'fixed' | 'auto'` (and `solver.objective_scale_value`, `solver.objective_scale_target`).
2. Benchmark BOTH scaling laws on the **exact 19-frame Exp 70 matrix** (8 witnessed feasible onset `status=8` frames, 10 clean `status=0` control frames, 2 certified infeasible frames, 1 crossing recovery frame) using `71/offline_fix_audit.py`:
   - **Candidate S1 (fixed)**: `scale = 1000.0`, `scaled_ftol = solve_ftol / scale` (matches Exp 70's proven matched-tolerance probe).
   - **Candidate S2 (auto constant per solve)**: `scale = max(1.0, min(1e6, max(abs(seed_value['objective']), float(np.linalg.norm(seed_value['gradient']))) / 100.0))`, `scaled_ftol = max(1e-11, solve_ftol / scale)`.
   - Select the candidate (documenting the full 19-frame table in `71/REPORT.md`) that achieves:
     - `0/8` `status=8` on the 8 witnessed feasible onset frames (all 8 passing `guarded_candidate` with original-unit residual `<= 1e-6`),
     - `10/10` `status=0` on the clean control frames with equal-or-better wall time and objective,
     - `2/2` certified infeasible frames STILL rejected (zero safety relaxation!).
3. **Strict Implementation Invariants**:
   - `scale` is computed ONCE from `seed_value` before calling `scipy.optimize.minimize(..., method="SLSQP")` and stays strictly constant throughout that solve.
   - Pass `fun = lambda x: evaluate_for_solver(x)["objective"] / scale`, `jac = lambda x: evaluate_for_solver(x)["gradient"] / scale`, and `ftol = scaled_ftol` to `minimize()`.
   - Inside `evaluate_for_solver`, `best` tracking, `status8_candidate` comparison, `costs` dictionary, `raw_violation`, and ALL guards MUST use **unscaled original-unit** values (`value["objective"]`, `seed_value["objective"]`).
   - Do NOT modify `CycleProblem.evaluate`, `batched_risk`, `required_clearance`, `dynamic_escape_floors`, or any relative cost weight (`goal_weight`, `control_diagonal`, `change_diagonal`, `risk.weight`, `slack_weight`).

### 3.3 Fix 2: Static Geometry Source Corrections (`71/experiment_src/sa_srm_mpc_ros/{lidar_obstacle_bridge.py, lidar_scene_policy.py}` + `71/configs/71_fixed/lidar_config.yaml`)

#### Fix 2a: Tighter Wall Segment Discretization with Guaranteed Zero Capacity Loss
1. Inspect `discretize_segments(segments, spacing)` in `lidar_obstacle_bridge.py` lines 40–58 and `lidar_config.yaml` (`segment_spacing: 1.0`, `max_static: 16`, `static_roi_radius: 2.3`).
2. Test tighter `segment_spacing` candidates (e.g., `0.35 m` and `0.40 m`, cutting max perpendicular wall inflation from `0.50 m` down to `0.175–0.20 m`) paired with raised `max_static` (e.g., `48` or `64`) — optionally deduplicating coincident shared endpoints within `0.02 m` (keeping the larger radius so segment enclosure is strictly preserved!).
3. **Hard Geometric & Performance Checks** (verified in `71/offline_fix_audit.py` across ALL raw scans from `67 crossing/03`, `mixed/08`, `dual/02`, `dual/06`):
   - **100% Segment Enclosure**: For every raw segment `[a, b]`, sample 50 points along `[a, b]` and verify every point lies inside at least one emitted disc (`max_uncovered_distance <= 1e-9`).
   - **Zero Wall Truncation**: `static_capacity_omitted == 0` across 100% of replayed scans (NEVER save corridor space by dropping wall discs at `max_static`!).
   - **Corridor Recovery**: At `67 crossing/03 plan 162` (`recording.jsonl` line 2356), verify perceived static gap improves from `-0.032 m` to `>= +0.20 m` (with true wall gap `+0.470 m`), and at `67 mixed/08 plan 150`, verify wall disc radius drops from `0.475 m` to `<= 0.20 m`.
   - **Compute Budget Check**: Benchmark `CycleProblem` + `IntegratedSolver` single-step solve time with the resulting larger `nstatic` (e.g., 25–45 static discs under KS condensation) and confirm solve P95 remains comfortably under `85 ms`.

#### Fix 2b: Slow Active Dynamic-Track Short-Chord Deduplication
1. Inspect `dynamic_supported_static_indices(circles, segments, dynamic, stamp, tolerance=.03)` in `lidar_scene_policy.py` lines 86–116.
2. Currently, a dynamic track can only deduplicate contained static fragments if `np.linalg.norm(mean[2:]) >= 0.12`. At `mixed/08 plan 219`, `r3_a` is an `active`, freshly observed (`abs(observed - stamp) < 1e-6`), dynamic (non-static-classified) track temporarily reversing at `0.041 m/s`, causing its `0.134 m` short chord (both endpoints strictly inside `track_radius + 0.03`) to emit two `r = 0.067 m` static discs right on top of the robot.
3. Extend `dynamic_supported_static_indices` with a **strictly guarded slow-track short-chord rule**:
   - Keep the existing `>= 0.12 m/s` support rule unchanged for fast tracks;
   - For a freshly observed (`abs(observed - stamp) < 1e-6`), `active` dynamic track (already filtered by `StaticClassifier` so stationary objects like `r3_static` are NOT in `dynamic`!) with speed `< 0.12 m/s`, allow deduplicating a **short segment** ONLY IF ALL of the following hold:
     1. Segment length `< min(0.7, 2.0 * radius)` (strictly a short chord, never a wall);
     2. BOTH endpoints lie inside the dynamic disc `norm(point - center) <= radius + tolerance`;
     3. The segment is **NOT wall-supported / wall-contiguous**: neither endpoint lies within `0.05 m` of any long wall segment (`length >= 0.7 m`) in the same scan (and the segment is not colinear with a nearby long wall).
   - Do NOT erase `wall_circles` or `classified_static` using slow tracks.
4. **Mandatory Adversarial Unit Tests**:
   - `mixed/08 plan 219` raw scan → segment 5 (`0.134 m`) IS deduplicated;
   - Distinct nearby static cylinder (`r3_static`, 0.5–0.8 m from a moving cylinder) → NOT erased;
   - Short wall fragment attached to / touching a `>= 0.7 m` wall near a slow moving cylinder → NOT erased;
   - Coasting, stale (`observed != stamp`), or tentative track → NEVER erases anything.

### 3.4 Fix 3: Non-Destructive Minor Speed-Limit Reduction (`71/experiment_src/sa_srm_mpc_ros/{node.py, core.py}`)
1. Inspect `node.py` lines 270–289 (`on_scene`) and `core.py` lines 177–186, 285–296, 373–415.
2. Root cause from Exp 70: When a coasting track drops `limit` slightly (`0.28 → 0.25 m/s`, `limit < previous`) while an escape plan is active (`dual/02 t=12.889`, `dual/06 t=23.084`) and **no brand-new unseen dynamic obstacle ID appeared** (`changed == False`), `node.py` line 277 executes:
   ```python
   self.supervisor.invalidate('occlusion speed limit', True)
   self.supervisor.stop_command(ros); self._publish_command(ros)
   ```
   wiping `self.state = None` and immediately commanding `v = 0` mid-escape, forcing a 1–2 tick standstill right in front of the oncoming cylinder!
3. Implement a **safe, bounded speed-limit transition** when `plan is not None and not changed and limit < previous`:
   - Keep `self.supervisor.speed = (self.supervisor.speed[0], limit)` and `SafeMPC._mark_plan_dirty(self)` (so a fresh replan under the new speed limit is dispatched immediately!).
   - **Do NOT call `invalidate(..., reset_state=True)` and do NOT command `v = 0`** IF ALL of the following safety conditions hold:
     1. `changed` is `False` (every incoming dynamic ID was already in `plan.request.obstacles`);
     2. The active `plan` is still unexpired (`ros + expiry_margin < plan_end(plan)`) and passes `_static_plan_safe(self, plan, static, ros, steady)`;
     3. The speed-limit reduction is physically reachable within one control step (`self.supervisor.v_cmd - limit <= abs(self.supervisor.acceleration[0]) * self.supervisor.dt + 1e-9`, e.g., `0.28 → 0.25 m/s` needs only `0.03 s` at `-1.0 m/s²`!).
   - Under those conditions: clamp `self.supervisor.v_cmd = min(self.supervisor.v_cmd, limit)` (or let the next tick smoothly enforce `min(v_cmd, limit)` while preserving the active plan's steering `omega` and remaining valid lease until the dirty replan returns), and emit a diagnostic trace event (e.g., `lidar_speed_limit_clamped`) so it is 100% observable in `controller.jsonl`.
   - If ANY of those conditions fail (e.g., `changed == True` new obstacle appeared, `_static_plan_safe` fails, or speed limit dropped sharply beyond one-step deceleration), preserve the existing conservative invalidate + stop behavior!
4. Verify via dedicated unit tests in `71/test_round2_fixes.py` covering:
   - Minor `0.28 → 0.25 m/s` limit drop during active escape plan with `changed=False` and safe static scene → plan retained, `state` NOT cleared, `v_cmd` clamped `<= 0.25`, immediate dirty replan triggered;
   - New obstacle ID (`changed=True`) → STILL immediately invalidates & stops;
   - Unsafe static scene (`_static_plan_safe == False`) → STILL immediately invalidates & stops;
   - Large speed-limit drop beyond one-step deceleration (e.g., `0.28 → 0.10 m/s`) → STILL invalidates & stops safely.

### 3.5 Stage A Offline Verification (`71/offline_fix_audit.py` + `71/test_round2_fixes.py`)
Must pass 100% BEFORE launching ANY Gazebo simulation:
1. Run existing mainline test suites against `71/experiment_src`:
   - `PYTHONPATH="$PWD/results/71_isolated_engineering_fixes_20261205/experiment_src:$PWD" python3 -m pytest -q tests`
   - `PYTHONPATH="$PWD/results/71_isolated_engineering_fixes_20261205/experiment_src:$PWD" /usr/bin/python3 -m pytest -q sa_srm_mpc_ros/test`
   *(Note: if any existing test in `sa_srm_mpc_ros/test` explicitly asserts the old `sim` `0.28 → 0.25` hard-stop behavior, document it transparently and run a copied/updated test check in `71/test_round2_fixes.py` rather than editing mainline `sa_srm_mpc_ros/test`!)*
2. Run `71/offline_fix_audit.py` verifying:
   - Exp 70 19-frame scaling comparison (`status8_before_after.json`)
   - Raw-scan static discretization & slow-track dedup audit (`static_geometry_audit.json`)
   - Byte-level SHA-256 verification of all 230 protected files in `67/protected_sha256.json`.
3. Write `71/gates_passed.json` only after Stage A passes 100%.

### 3.6 Stage B Pre-Declared Gazebo Closed-Loop Verification (`71/run_validation_71.py`)
Use the EXACT frozen inputs from `67/trials_manifest.json` (NO cherry-picking, NO selective reruns, serial execution at `RTF=1.0`, `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, isolated ROS domain & Gazebo port via `allocate`, exact `67/posthoc_metrics.py` + `evaluate_wall_dynamic.py`):

**Pre-declared 18-trial validation matrix** (`71/validation_manifest.json`, frozen before launch):
- **Tier A — 12 Hard / Previously Failed or Low-Wall-Gap Seeds**:
  - 4 historical 67 failures × `nominal`: `crossing/03`, `dual/02`, `dual/06`, `mixed/08`
  - 4 historical 67 failures × `impaired`: `crossing/03`, `dual/02`, `dual/06`, `mixed/08`
  - 4 additional near-wall/low-acceptance 67 seeds × `nominal`: `crossing/04`, `crossing/07`, `dual/03`, `mixed/09`
- **Tier B — 6 Clean Nominal Controls** (verify zero regression on clean scenarios):
  - `crossing/00`, `crossing/01`, `dual/00`, `dual/01`, `mixed/00`, `mixed/01` × `nominal`

*(Skip legacy `occlusion` because Exp 67–69 already proved its geometry never comes closer than 1.55 m.)*

Support `--resume` cleanly (never overwriting completed trials). After all 18 trials finish, run `71/collect_71.py` to generate:
- `71/trial_metrics.csv` & `71/trial_metrics.json` (all 18 trials, plus solver `status=8` above-floor/breached counts, `static_solve_budget` counts, `static_capacity_omitted` max, `worker_p95_ms`, `worker_max_ms`, `acceptance_fraction`, `raw_slsqp_success_fraction`, `rtf`)
- `71/paired_comparison_vs_67_69.csv` (exact paired-seed deltas vs 67 nominal and 69 impaired adaptive)
- `71/REPORT.md` with clear tables, honest reporting of ANY remaining failure/edge case, and an explicit **Round 3 Go/No-Go verdict**.

---

## 4. Constraints & Non-Goals

- **HARD CONSTRAINT**: Do NOT modify ANY file outside `/home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205/`. All 230 entries in `67/protected_sha256.json`, plus mainline `integration/`, `mpc/`, `prediction/`, `risk/`, `sa_srm_mpc_ros/`, `sa_srm_mpc_gazebo/`, and `results/67*`, `68*`, `69*`, `70*` MUST remain byte-for-byte untouched.
- **TASK-SPEC FORMULA INTEGRITY**: Zero modifications to KF/CV prediction, Proximity-Velocity Random Loss, `sigma -> theta` mapping, Exponential Spectral Weights, Monte Carlo SRM, MPC relative cost weights (`goal`, `control`, `lambda_R`, `slack_weight`), or dynamic chance constraint formulation.
- **NO SELECTIVE RETRIES**: Every executed Gazebo trial is retained and reported. If any trial fails, report it honestly and diagnose why.
- **CLEANUP**: Ensure all Gazebo/ROS child processes terminate cleanly after completion (verify zero lingering `gzserver`/`ros2`/`python3` experiment processes).

---

## 5. Verification Commands

Run in a sourced ROS 2 Humble + `perception_ws` + `runtime_ros` environment and verify exit code `0`:

```bash
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source /home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash

cd /home/changes/Research/SA_SRM_MPC/results/71_isolated_engineering_fixes_20261205
python3 prepare_71.py
python3 offline_fix_audit.py
PYTHONPATH="$PWD/experiment_src:/home/changes/Research/SA_SRM_MPC" python3 -m pytest -q test_round2_fixes.py
PYTHONPATH="$PWD/experiment_src:/home/changes/Research/SA_SRM_MPC" python3 -m pytest -q /home/changes/Research/SA_SRM_MPC/tests
python3 run_validation_71.py
python3 collect_71.py
```

And verify zero tracked mainline modifications via:
```bash
git -C /home/changes/Research/SA_SRM_MPC status -s
```

---

## 6. Acceptance Criteria

1. **Zero Mainline Contamination**: All 230 protected SHA-256 entries match `67/protected_sha256.json`; `71/fixes_vs_67.patch` is minimal, clean, and touches ONLY the 3 scoped engineering items.
2. **Stage A Offline Gates**:
   - Scaling fix achieves `0/8` `status=8` on the 8 witnessed Exp 70 feasible onset frames, `10/10` `status=0` on clean controls, and `2/2` rejection on certified infeasible frames.
   - Tighter wall cover achieves `100%` segment enclosure (`max_uncovered <= 1e-9`) and `static_capacity_omitted == 0` across all replayed scans, restoring `crossing/03 plan 162` static gap from `-0.032 m` to `>= +0.20 m`.
   - Slow-track dedup removes `mixed/08 plan 219` segment 5 while passing all adversarial wall / distinct-static-cylinder / coasting-track tests.
   - Speed-limit continuity passes all 4 supervisor unit tests (minor drop retains & clamps; new obstacle / unsafe static / sharp drop still stops).
3. **Stage B 18-Trial Gazebo Closed-Loop Results**:
   - All 18/18 trials complete with valid `recording.jsonl`, `controller.jsonl`, `summary.json`, and `posthoc_metrics.json` (zero validity/coverage errors, zero orphaned Gazebo processes).
   - Clear paired comparison table against 67/69 on safe arrival rate, minimum cylinder/wall gap, acceptance rate, `status=8` counts, `static_solve_budget` counts, `static_capacity_omitted`, and worker P95/max latency (`< 85 ms` / `< 100 ms`).
4. **Actionable Report**: `71/REPORT.md` gives an unambiguous, evidence-backed **Go / No-Go** verdict for proceeding to Round 3 (unbiased 4-variant paired ablation + CPA & decision-moment visualizations).
