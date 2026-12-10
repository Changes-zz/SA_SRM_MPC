# Round 1 Task Specification: Deep Onset Forensics & SLSQP `status=8` / SRM Gradient Audit (Exp 70)

## 1. Objective

Close the unresolved root-cause gate from Experiment 68 (`results/68_offline_forensics_20261205`) and mathematically explain the two critical anomalies discovered across Experiments 67, 68, and 69 — **purely offline, without launching ROS/Gazebo and without modifying any protected mainline file**:

1. **True Onset Forensics (BEFORE collision/deadlock)**:
   Experiment 68's `replay_probe.py` replayed snapshots closest to `closest.stamp` (after the robot had already crossed `hard_gap = 0.02 m` into negative perceived gap, making step-1 constraints mathematically infeasible with `slack = 15,000–85,000`). We need an **onset-first** causal reconstruction (starting 5–10 seconds BEFORE the first fallback/rejection/intrusion) for all four 67 failures (`crossing/03`, `dual/02`, `dual/06`, `mixed/08`) plus 69's `dual/02 impaired` and `dual/06 impaired` (`adaptive` vs `no_srm`).
2. **Mathematical Audit of SLSQP `status=8` & the `λ_R=0` vs SRM Divergence**:
   In Experiment 69 (`dual/02` and `dual/06` `impaired`), `no_srm` (`λ_R=0`) had 5–10× fewer SLSQP `status=8` ("Positive directional derivative for linesearch") failures than SRM-enabled variants (`adaptive`, `theta=0`, `theta=5`), even though `no_srm` had similar/slightly higher p50 wall time. Determine with exact numerical proof whether `status=8` on **feasible** onset frames is caused by:
   - an analytical gradient / Jacobian bug in `CycleProblem` (`batched_risk`, `condense_static` KS softmin, `condense_dynamic` squared hinge, or `rollout_sensitivities`);
   - genuine non-smooth kinks (`np.argsort` order swaps in SRM, `max(0, closing)` kinks, or `max(0, clearance - d)` slack kinks);
   - ill-conditioning from `slack_weight = 5000.0` vs `goal/risk/control` scales;
   - or trajectory-branch divergence rather than per-step solver failure.
3. **Code-Line Attribution of Three Specific Structural Mechanisms**:
   Pinpoint the exact mechanisms (with file paths, line numbers, and concrete frame evidence) for:
   - **Mechanism A (`crossing/03`)**: Wall static circles inflating to `r ≈ 0.491 m`, pushing perceived static gap to `-0.032 m < hard_gap` while ground-truth wall gap is `+0.439 m`, causing 69.5 s permanent deadlock.
   - **Mechanism B (`mixed/08`)**: Tiny static circles (`r ≈ 0.067 m`) appearing ~15 cm from `dyn[0]` (`(-1.108, 1.253), r=0.206`), bypassing Experiment 58's fragmented-arc deduplication and driving perceived static gap to `-0.039 m`.
   - **Mechanism C (`dual/02`, `dual/06`)**: Away from walls (`min_sg > 1.0 m`), `escape_candidate` activating and accelerating/turning toward the cylinder path (`dgaps: 0.326 → 0.206` and `0.163 → 0.049`) until `hard_gap` is breached and the robot emergency-stops into an oncoming collision.

---

## 2. Context & Key Files

- Workspace root: `/home/changes/Research/SA_SRM_MPC`
- Output directory (NEW, isolated — create all scripts, data, tests, and report here):
  `/home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205/`
- Protected mainline SHA-256 manifest (MUST remain 100% unchanged):
  `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/protected_sha256.json`
- Core solver / evaluation / perception sources to inspect (READ-ONLY):
  - `/home/changes/Research/SA_SRM_MPC/integration/evaluation.py` (`batched_risk`, `conservative_softmin`, `CycleProblem`, `rollout_sensitivities`)
  - `/home/changes/Research/SA_SRM_MPC/integration/solver.py` (`dynamic_escape_floors`, `escape_better_than_braking`, `static_escape_violation`, `IntegratedSolver.solve`, `guarded_candidate`, preset candidates)
  - `/home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/sa_srm_mpc_ros/lidar_obstacle_bridge.py`
  - `/home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/sa_srm_mpc_ros/lidar_scene_policy.py`
  - `/home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/sa_srm_mpc_ros/lidar_tracks.py`
  - `/home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/sa_srm_mpc_ros/srm_shadow.py`
- Existing experiment logs & configs (READ-ONLY):
  - 67 baseline: `/home/changes/Research/SA_SRM_MPC/results/67_statistical_eval_framework_20261204/`
    - `trials/{crossing_seed03,dual_seed02,dual_seed06,mixed_seed08}_nominal/{controller.jsonl,recording.jsonl}`
    - `configs/58_baseline/integration_config.yaml`
    - `experiment_src/`
  - 68 preliminary forensics: `/home/changes/Research/SA_SRM_MPC/results/68_offline_forensics_20261205/{REPORT.md,replay_probe.py,cold_replay.json}`
  - 69 ablation probe: `/home/changes/Research/SA_SRM_MPC/results/69_ablation_probe_20261205/`
    - `trials/dual_seed02_impaired_{adaptive,theta0,theta5,no_srm}/controller.jsonl`
    - `trials/dual_seed06_impaired_{adaptive,theta0,theta5,no_srm}/controller.jsonl`
    - `trials/mixed_seed08_impaired_{adaptive,theta0,theta5,no_srm}/controller.jsonl`
    - `configs/`

---

## 3. Detailed Specification

Create clean, modular, reproducible scripts inside `/home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205/`:

### Part A: `onset_forensics.py` → `onset_timelines.json` + `onset_summary.csv`
For each of the 4 failed 67 nominal trials (`crossing_seed03`, `dual_seed02`, `dual_seed06`, `mixed_seed08`) AND 69's `dual_seed06_nominal_adaptive` + `dual_seed02_impaired_{adaptive,no_srm}` + `dual_seed06_impaired_{adaptive,no_srm}`:
1. Identify the **true onset frame** `plan_id_onset`: the first frame in the incident sequence (within 15 s before `closest.stamp` or before permanent stall in `crossing/03`) where ANY of the following begins:
   - first `fallback_reason != ""`, OR
   - first `accepted == False`, OR
   - first `dyn_gap0 < nominal_gap` (escape regime entered), OR
   - first `min_static_gap < d_min (0.10 m)`.
2. Extract a complete per-plan causal timeline from `plan_id_onset - 20` through the incident peak (or first 40 frames of deadlock), recording for every frame:
   - `plan_id`, `ros`, robot `(x, y, yaw, v)`, `speed_limit`, `effective_speed_limit`
   - ground-truth obstacle poses/velocities interpolated at `state_stamp` from `recording.jsonl` (only within valid time support; no extrapolation)
   - perceived dynamic obstacles (`pos`, `vel`, `radius`, `gap0`, `first_step_gap`, `nominal_gap`, `escaping`, `sigma_max`, `theta_max`)
   - nearest 3 perceived static circles `(x, y, r, surface_gap)` and **ground-truth classification**: whether each static circle's center lies within `0.35 m` of a true wall (using `scene1` wall geometry) vs within `0.35 m` of a moving cylinder's ground truth!
   - solver result: `accepted`, `status`, `fallback_reason`, `iterations`, `elapsed_ms`, `warm_started`, `costs` (`goal`, `control`, `risk`, `slack`, `total`), `first_step_slack`, executed `(a, omega)` and predicted step-1..5 `min_dyn_gap` vs `min_static_gap`.
3. For **Mechanism A (`crossing/03`)**, **Mechanism B (`mixed/08`)**, and **Mechanism C (`dual/02`, `dual/06`)**, also trace the exact upstream code path:
   - In `crossing/03`: inspect `recording.jsonl` raw lidar segments/circles around `t = 16.5–20.5 s` and trace in `lidar_obstacle_bridge.py` / `lidar_scene_policy.py` how `r ≈ 0.491 m` wall circles are generated (e.g., segment-to-circle radius formula, chord half-length, padding) and why the robot entered `min_sg = -0.032 m` while ground-truth wall gap remained `0.439 m`.
   - In `mixed/08`: inspect `recording.jsonl` raw lidar circles/segments around `t = 22.0–24.5 s` and trace why `r ≈ 0.067 m` circles near `dyn[0]` survived deduplication (`refine_fragmented_circles` / segment-containment check) and entered `static_obstacles`.
   - In `dual/02` and `dual/06`: replay the exact `escape_candidate` onset frames (`dual/02` `plan_id 65–80`, `dual/06` `plan_id 170–185`) with reconstructed warm start (by chaining accepted `controls` from the prior `plan_id`) and log:
     - why SLSQP failed or hit budget on those frames;
     - which exact preset candidate in `solver.py` lines 441–459 (`best`) won `guarded_candidate` and `escape_better_than_braking`;
     - why the winning `escape_candidate` reduced `dgaps` over successive cycles (`0.326 → 0.206`, `0.163 → 0.049`) instead of increasing clearance!

### Part B: `gradient_and_status8_audit.py` → `status8_audit.json` + `gradient_check.csv`
Select **at least 16 feasible onset frames** (strictly requiring `min_dyn_gap1 >= 0.02 m` and `min_static_gap0 >= 0.02 m` so the problem is NOT already trivially infeasible!):
- 8 feasible `status=8` frames from 67 (`crossing/03`, `dual/02`, `dual/06`, `mixed/08`) and 69 (`dual/02 impaired`, `dual/06 impaired`, `mixed/08 impaired`), using reconstructed warm start from the immediately preceding accepted plan in `controller.jsonl` (when `warm_started=True`) as well as cold start (`warm_started=False`);
- 8 feasible `status=0` (clean) frames from near-wall / close-encounter moments as controls.

For every selected feasible frame, build the exact `CycleProblem` (with `expected_acceleration_std=0.4`, exact `seed = 20261032 + plan_id`, `condense_static=True`, `condense_dynamic=True`) and run **four diagnostic experiments** (all strictly in-memory inside the audit script; zero edits to `integration/`):
1. **Exact Finite-Difference Gradient & Jacobian Verification**:
   - At `x0` AND at the exact SLSQP termination iterate `x_final` (captured via a wrapper callback around `problem.evaluate` / `minimize` callback):
   - Compare analytical `gradient` against central finite differences (`eps = 1e-6` and `1e-7`) for:
     - total objective `J_total`
     - individual components: `J_goal`, `J_control`, `lambda_R * J_risk`, `J_slack_dynamic`, `J_slack_static`
   - Compare analytical `constraint_jac` against central finite differences (`eps = 1e-6`, `1e-7`) for both dynamic constraints and KS `conservative_softmin` static constraints.
   - Report max abs error, max rel error, cosine similarity, and specifically detect:
     - **SRM sort-order flips** within `±1e-6` perturbation (`order(x + eps*e_i) != order(x - eps*e_i)`);
     - **`closing = 0` sign flips** within `±1e-6`;
     - **`slack = 0` hinge flips** within `±1e-6`;
     - **KS softmin `beta` value and gradient norm / condition scale**.
2. **Same-State Controlled Ablation (`adaptive` vs `theta=0` vs `theta=5` vs `lambda_R=0`)**:
   - On the EXACT SAME feasible `status=8` frames (identical robot state, obstacles, static circles, warm start, frozen MC samples, no time budget limit):
   - Run SLSQP with `adaptive`, `fixed_theta=0`, `fixed_theta=5`, and `lambda_R=0`.
   - Also test two diagnostic-only numerical probes (in-memory only, NOT modifying mainline):
     - **Probe 1 (Objective scaling)**: divide objective & gradient by `1000.0` (or `max(1.0, |J(x0)|/100)`) to test if `slack_weight = 5000` (`J ~ 10^4`) causes SLSQP precision/linesearch breakdown (`ftol` / BFGS Hessian scaling).
     - **Probe 2 (Explicit vs Condensed slacks)**: compare `condense_static=False, condense_dynamic=False` vs `condense_static=True, condense_dynamic=True` on the exact same frame to test if condensed KS/hinge elimination triggers `status=8`.
   - Record `status`, `success`, `accepted`, `nit`, `nfev`, `objective`, `raw_violation`, `wall_ms` for every variant & probe!

### Part C: `test_audit_integrity.py` & `REPORT.md`
1. Write a fast pytest suite `test_audit_integrity.py` verifying:
   - Protected mainline SHA-256 hashes match `results/67_statistical_eval_framework_20261204/protected_sha256.json` 100% (`0` modified files).
   - 67, 68, 69 source directories are untouched.
   - Reconstructed `CycleProblem` matches logged online `costs` / `theta` on at least 4 reference frames (within tight float tolerance, confirming zero input-mismatch bugs like 68's initial missing `q=0.4`).
   - All finite-difference checks and timeline JSONs are finite, non-empty, and schema-valid.
2. Write a concise, evidence-first `/home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205/REPORT.md` answering:
   - **Verdict on Stage 1 Gate 1** (Closed? Which parts are concrete engineering/numerical defects vs genuine 2 s local-planning limits?).
   - **Exact root cause of each of the 4 failed 67 trials** (`crossing/03`, `dual/02`, `dual/06`, `mixed/08`) with exact timestamps, `plan_id`, numbers, and code lines.
   - **Exact mathematical verdict on `status=8` and why `λ_R=0` had fewer `status=8` in 69 `dual impaired`**: gradient bug vs non-smooth kink vs objective scaling vs KS condensation vs trajectory-branch divergence (backed by the controlled same-state table!).
   - **Concrete, minimal Round 2 recommendation** (ranked by impact vs risk, strictly preserving all task-spec formulas: KF, Random Loss, `sigma -> theta`, SRM, MPC objective, chance constraint).

---

## 4. Constraints & Non-Goals

- **HARD CONSTRAINT**: Do NOT modify ANY file outside `/home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205/`. Every file in `results/67_statistical_eval_framework_20261204/protected_sha256.json`, plus `integration/`, `mpc/`, `prediction/`, `risk/`, `sa_srm_mpc_ros/`, `sa_srm_mpc_gazebo/`, and `results/67*`, `68*`, `69*` MUST remain byte-for-byte untouched.
- **NO ROS / NO GAZEBO** in Round 1: purely offline Python analysis and solver replay.
- **No cherry-picking or speculation**: every claim in `REPORT.md` must cite exact `plan_id`, timestamp, file/line, and numerical table output from the generated JSON/CSV files.
- Do NOT fabricate or extrapolate ground truth outside valid `recording.jsonl` intervals (same `<= 0.25 s` support rule as 66/67).

---

## 5. Verification Commands

Run all of the following before finishing and verify exit code `0`:

```bash
cd /home/changes/Research/SA_SRM_MPC/results/70_deep_onset_and_gradient_audit_20261205
python3 onset_forensics.py
python3 gradient_and_status8_audit.py
python3 -m pytest -q test_audit_integrity.py
```

Also verify protected mainline integrity via `git status -s` from `/home/changes/Research/SA_SRM_MPC` showing no new modifications to tracked mainline files.

---

## 6. Acceptance Criteria

1. All 4 scripts/reports (`onset_forensics.py`, `gradient_and_status8_audit.py`, `test_audit_integrity.py`, `REPORT.md`) and data outputs (`onset_timelines.json`, `onset_summary.csv`, `status8_audit.json`, `gradient_check.csv`) exist in `results/70_deep_onset_and_gradient_audit_20261205/` and regenerate cleanly with exit code 0.
2. `test_audit_integrity.py` passes 100%, including byte-level SHA-256 verification of all 54 protected mainline files and online-vs-replay consistency checks.
3. Every one of the 4 failed 67 trials has its **pre-collision / pre-deadlock onset** traced cleanly (NOT post-collision frames), and Mechanisms A, B, and C each have exact file/line attribution.
4. At least 16 **strictly feasible** (`min_dyn_gap1 >= 0.02`, `min_static_gap0 >= 0.02`) onset frames undergo exact central-difference gradient/Jacobian audit + controlled same-state ablation (`adaptive`, `theta=0`, `theta=5`, `lambda_R=0`, objective-scaling probe, condensed-vs-explicit probe), yielding an unambiguous verdict on `status=8`.
5. `REPORT.md` directly enables the Round 2 Go/No-Go decision without requiring any further exploratory guesswork.
