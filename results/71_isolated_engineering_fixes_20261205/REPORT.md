# Experiment 71 | Isolated engineering fixes

**Round 2 (Exp 72 Unbiased Ablation) No-Go.** Stage A passed. Stage B retained 18/18 serial trials with 18/18 valid traces and 16/18 safe arrivals.

## Stage A

| Gate | Required | Automatic retry |
|---|---:|---:|
| Feasible onset frames ending in status 8 | 0/8 | 0/8 |
| Guarded onset plans with violation ≤1e-6 | 8/8 | 8/8 |
| Clean controls with status 0, acceptance, identical objective and zero retries | 10/10 | 10/10 |
| Certified infeasible frames rejected | 2/2 | 2/2 |
| Raw scans passing enclosure and capacity gates | 2,814 | 2,814 |
| Protected SHA-256 entries unchanged | 230 | 230 |
| Mainline / ROS / adversarial tests passed | 264 / 300 / ≥16 | 264 / 300 / 20 |

The solver starts unscaled. One retry can use a constant seed-derived scale and the original solve_ftol after unusable status 8 with at least 15 ms remaining. Budget interruption uses the existing guarded incumbent. Clean controls invoked exactly one minimization and performed zero retry work. Raw and returned objectives were bit-identical to the unscaled replays across all ten controls, and the decisions and iteration counts matched.

The 21-frame matrix uses a deterministic solver clock. Measured SLSQP time is recorded separately. Adversarial tests exercise the remaining-budget check and interruption during retry.

| Exp 70 onset | First pass | Automatic retry | Raw guard | Returned violation | Combined SLSQP ms |
|---|---:|---:|---|---:|---:|
| dual_seed02_nominal:66 | 8 | 0 | pass | 0 | 54.4 |
| dual_seed06_nominal:185 | 8 | 0 | pass | 0 | 39.7 |
| mixed_seed08_nominal:146 | 8 | 0 | incumbent accepted | 1.7e-07 | 57.6 |
| dual_seed02_impaired_adaptive:82 | 8 | 0 | pass | 0 | 51.7 |
| dual_seed02_impaired_no_srm:65 | 8 | 0 | pass | 0 | 37.4 |
| dual_seed06_impaired_adaptive:93 | 8 | 0 | pass | 0 | 79.4 |
| dual_seed06_impaired_no_srm:74 | 8 | 0 | pass | 0 | 44.5 |
| mixed_seed08_impaired_adaptive:280 | 8 | 0 | pass | 0 | 44.7 |

Automatic scaling reached status 0 on all eight feasible onset frames. Fixed scaling reached status 9 for impaired dual/06:93 and needed 128.2 ms of combined SLSQP time. Mixed/08:146 had a 0.11 mm raw chord residual and passed via the existing guarded incumbent. The recovery frame was replayed outside the gate counts.

Geometry replay omitted zero static detections at capacity 64 and measured a +0.271 m perceived gap at crossing/03:162. Mixed/08:219 removed the duplicate short chord. The 48-scene offline solve P95 was 78.58 ms. Formula checks passed.

The two candidate retry tolerance rules are numerically identical on 7/8 feasible onsets. On dual_seed06_nominal:185, the original tolerance 0.0003 used 12 retry iterations (15.7 ms). The floored rule 3e-05 used 16 iterations (21.6 ms). Guarded acceptance was True and True, respectively.

## Stage B | Frozen paired suite

The manifest ran 14 nominal and four impaired trials, including six clean nominal controls. The simulator requested RTF 1.0 and the runner set OpenBLAS and OMP thread counts to 1. Each manifest entry ran once. Nominal pairs use Exp 67 and impaired pairs use Exp 69 adaptive. Deltas are Exp 71 minus its reference.

Safe arrival requires a verified goal and continuous truth gaps of at least 0.02 m for circles and walls. Status-8 counts classify final solver statuses with the Exp 70 static-state and one-step dynamic gap screen. Retry and clamp counts come from controller traces. The raw success column follows the frozen Exp 67 evaluator’s solver_success definition. Static budget counts include rejected results and guarded incumbents returned at the deadline. Peak capacity omission comes from recorded scene diagnostics.

| Trial | Outcome | Safe (ref→71) | Arrival s | Δ penalized s | Circle m (Δ) | Wall m (Δ) | Worker P95/max ms | Δ P95 ms | Accept/raw % | RTF | Status 8 above/breached | Budget | Capacity | Retry | Clamp |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| crossing_seed00_nominal | goal_reached | 1→1 | 21.04 | 1.19 | 0.477 (-0.073) | 1.573 (-0.009) | 45.6/56.8 | 1.2 | 100.0/100.0 | 0.999 | 0/0 | 0 | 0 | 0 | 3 |
| dual_seed00_nominal | goal_reached | 1→1 | 21.79 | 1.13 | 0.672 (-0.084) | 1.269 (-0.011) | 57.6/78.4 | 8.8 | 100.0/98.6 | 0.999 | 1/0 | 2 | 0 | 3 | 2 |
| mixed_seed00_nominal | goal_reached | 1→0 | 35.83 | 57.74 | -0.010 (-0.155) | 0.236 (-0.285) | 74.2/79.5 | 4.6 | 79.7/85.7 | 1.000 | 1/28 | 22 | 0 | 31 | 0 |
| crossing_seed01_nominal | goal_reached | 1→1 | 20.52 | -1.00 | 0.701 (0.053) | 1.287 (0.226) | 44.4/55.3 | 2.8 | 100.0/100.0 | 1.000 | 0/0 | 0 | 0 | 0 | 4 |
| dual_seed01_nominal | goal_reached | 1→1 | 41.33 | 2.88 | 0.527 (0.038) | 0.248 (-0.975) | 77.8/79.4 | 20.5 | 99.3/91.6 | 1.000 | 0/0 | 32 | 0 | 0 | 3 |
| mixed_seed01_nominal | goal_reached | 1→1 | 21.78 | -0.41 | 0.505 (-0.005) | 1.674 (0.000) | 50.3/73.8 | 3.2 | 100.0/99.5 | 1.000 | 0/0 | 0 | 0 | 0 | 2 |
| dual_seed02_impaired | goal_reached | 0→0 | 43.21 | 0.00 | -0.095 (-0.001) | 1.674 (1.168) | 79.1/84.2 | 0.7 | 77.5/72.3 | 0.999 | 1/28 | 50 | 0 | 55 | 4 |
| dual_seed02_nominal | goal_reached | 0→1 | 49.02 | -40.98 | 0.251 (0.346) | 0.251 (-0.272) | 78.4/80.2 | 0.1 | 99.6/81.4 | 1.000 | 13/0 | 38 | 0 | 23 | 4 |
| crossing_seed03_impaired | goal_reached | 1→1 | 41.44 | -7.01 | 0.265 (0.077) | 0.255 (-0.184) | 76.4/79.6 | -1.9 | 96.9/89.2 | 1.000 | 4/0 | 27 | 0 | 5 | 3 |
| crossing_seed03_nominal | goal_reached | 0→1 | 39.57 | -50.43 | 0.176 (-0.128) | 0.243 (-0.196) | 76.6/79.0 | -2.5 | 91.5/90.3 | 1.080 | 3/0 | 26 | 0 | 4 | 0 |
| dual_seed03_nominal | goal_reached | 1→1 | 48.03 | -0.99 | 0.287 (0.223) | 0.268 (-0.259) | 59.2/79.1 | -4.8 | 99.6/95.8 | 1.000 | 1/0 | 7 | 0 | 2 | 4 |
| crossing_seed04_nominal | goal_reached | 1→1 | 33.59 | -2.07 | 0.129 (0.039) | 0.272 (-0.151) | 65.0/78.5 | -4.5 | 100.0/92.5 | 1.000 | 0/0 | 3 | 0 | 0 | 4 |
| dual_seed06_impaired | goal_reached | 0→1 | 44.75 | -45.25 | 0.044 (0.140) | 0.268 (-0.246) | 61.3/79.6 | -11.5 | 84.0/89.0 | 1.000 | 0/17 | 27 | 0 | 19 | 4 |
| dual_seed06_nominal | goal_reached | 0→1 | 44.70 | -45.30 | 0.109 (0.213) | 0.274 (-0.179) | 57.6/80.2 | -20.5 | 85.2/96.9 | 1.000 | 1/0 | 10 | 0 | 2 | 3 |
| crossing_seed07_nominal | goal_reached | 1→1 | 38.11 | -2.04 | 0.513 (0.331) | 0.265 (-0.259) | 66.0/78.8 | 9.5 | 100.0/97.1 | 1.000 | 0/0 | 10 | 0 | 0 | 0 |
| mixed_seed08_impaired | goal_reached | 0→1 | 21.19 | -68.81 | 0.673 (0.777) | 1.172 (0.690) | 46.2/78.4 | -31.7 | 100.0/98.1 | 1.000 | 0/0 | 2 | 0 | 1 | 3 |
| mixed_seed08_nominal | goal_reached | 0→1 | 20.02 | -69.98 | 0.665 (0.648) | 1.276 (0.793) | 43.7/53.2 | -35.2 | 100.0/100.0 | 0.999 | 0/0 | 0 | 0 | 0 | 2 |
| mixed_seed09_nominal | goal_reached | 1→1 | 44.12 | -2.97 | 0.170 (0.041) | 0.743 (0.193) | 78.1/81.5 | -0.2 | 98.0/82.4 | 1.000 | 7/0 | 47 | 0 | 15 | 4 |

Against 67, safe arrivals changed from 10/14 to 13/14. Improved pairs numbered 4 and regressed pairs numbered 1. Median paired changes were -1.52 s in penalized time and 0.61 ms in worker P95.

Against 69_adaptive, safe arrivals changed from 1/4 to 3/4. Improved pairs numbered 2 and regressed pairs numbered 0. Median paired changes were -26.13 s in penalized time and -6.67 ms in worker P95.

Above-floor final status 8 counts across the 18 runs changed from 147 to 32. Breached-floor counts changed from 1174 to 73. Exp 71 traces recorded 160 retries and 49 minor speed-limit clamps.

## Exceptions and readiness

Slow trials use the Exp 67 thresholds of worker P95 ≥85 ms, worker maximum ≥100 ms, or RTF <0.99. The three fixes ran together, so assigning effects to individual fixes requires an ablation.

The frozen evaluator reports RTF 1.080 for crossing_seed03_nominal. The initial watchdog ticks began before the first simulation clock update. From the first request onward RTF was 0.99959.

The suite had 0 timeouts and 0 trials outside the timing thresholds. The maximum recorded static capacity omission was 0.

- **mixed_seed00_nominal** ended with goal_reached after 41.6 wall seconds. Terminal goal error 0.012 m. Nearest truth circle r3_a at -0.010 m and wall gap 0.236 m. Worker P95/max 74.2/79.5 ms, 0 worker results ≥100 ms and 0 late-completion events. RTF 1.000. Leading rejection reasons were solver failure (63), safety guard: first_step_slack_guard (15). Validity errors were none.
  Near the closest supported odometry sample at ROS 23.304 s, robot speed was 0.000 m/s. In the surrounding one-second window, 15/15 results were rejected and 12 ended in status 8.
- **dual_seed02_impaired** ended with goal_reached after 48.9 wall seconds. Terminal goal error 0.100 m. Nearest truth circle r3_a at -0.095 m and wall gap 1.674 m. Worker P95/max 79.1/84.2 ms, 0 worker results ≥100 ms and 0 late-completion events. RTF 0.999. Leading rejection reasons were solver failure (100). Validity errors were none.
  Near the closest supported odometry sample at ROS 14.700 s, robot speed was 0.000 m/s. In the surrounding one-second window, 13/13 results were rejected and 6 ended in status 8.

Process cleanup passed and protected-file verification passed.

**Round 2 recommendation is No-Go.** The safety outcomes and paired regression listed above block promotion to Exp 72.

Per-trial metrics and paired deltas are in trial_metrics.csv, trial_metrics.json and paired_comparison_vs_67_69.csv. The original posthoc outputs are retained under trials/.
