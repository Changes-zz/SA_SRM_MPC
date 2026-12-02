# Crossing prediction-horizon sweep and optimization validation

The baseline sweep found its best overall balance at **3.0–4.0 s**. The 3.5 s run arrived fastest and traveled the shortest path. The 4.0 s run had the lowest mean objective per step and converged on every SLSQP solve. At a 0.2 s model step, both the 4.0 and 5.0 s horizons met the 100 ms P95 latency target at measured RTF above 0.999. Their cost results differed. The coarser 4.0 s run paid more slack cost, while the coarser 5.0 s run reached the goal much faster with lower slack cost and a comparable mean terminal uncertainty.

## Trial settings

All trials use the crossing scenario, the same start `(0, -1, π/2)` and goal `(0, 4)`, a 0.28 m/s command cap, and LiDAR acceleration standard deviation 0.40 m/s². The robot uses `/ground_truth/odom` with world-frame velocity for self-localization, following the Round 58/59 convention. The obstacle pipeline and RViz obstacle displays consume LiDAR estimates. The Gazebo cylinder pose is recorded separately for the offline audit.

| Trial group | N | Model step (s) | Nominal RTF | Solve budget (wall s) | Execution prefix (knots) | Observation age (sim s) |
|---|---:|---:|---:|---:|---:|---:|
| Sweep 2.0–3.0 s | 20, 25, 30 | 0.10 | 0.50 | 2.0 | 3 | 0.5 |
| Sweep 3.5–4.0 s | 35, 40 | 0.10 | 0.50 | 2.0 | 4 | 0.5 |
| Sweep 5.0, 7.0, 9.0 s | 50, 70, 90 | 0.10 | 0.20 | 5.0 | 6 | 1.5 |
| Coarse-step 4.0 and 5.0 s | 20, 25 | 0.20 | 1.00 | 0.5 | 3 | 0.6 |
| Multiseed 2.0 s | 20 | 0.10 | 0.50 | 2.0 | 3 | 0.5 |

The declared solve budget is a wall-clock ceiling. The live deadline is also limited by the time left on the forecast and executable prefix. The coarse-step runs use a 0.60 s prediction-time prefix with the existing 50 ms wall-clock command timer and 100 ms lease. The final verification receipt records the observed tick cadence and lease duration.

The isolated changes cover cost telemetry, timing, the optional coarser step, and the four-seed wrapper. The CV Kalman filter, random loss, adaptive risk preference, exponential SRM, objective weights, and chance constraints use the same mathematical definitions throughout. [Task book](../../docs/01_任务书与总体设计/SA_SRM_MPC_算法实现任务书.md) · [Python diff](experimental_diff.patch) · [Launch diff](launch_diff.patch)

## Baseline sweep

| T (s) | Arrival (sim s) | Path (m) | Min cylinder / wall gap (m) | SLSQP success | P95 solve (ms) | Mean J total / N | Mean J slack / N |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 2.0 | 31.005 | 6.528 | 0.392 / 0.991 | 98.0% | 55.2 | 493.32 | 483.83 |
| 2.5 | 32.253 | 7.103 | 0.298 / 0.655 | 92.6% | 72.0 | 16.59 | 6.65 |
| 3.0 | 26.886 | 5.325 | 0.534 / 1.299 | 99.3% | 104.0 | 8.99 | 0.713 |
| 3.5 | 25.636 | 5.254 | 0.548 / 1.437 | 99.8% | 131.9 | 7.21 | 0.124 |
| 4.0 | 25.737 | 5.357 | 0.755 / 1.644 | 100.0% | 196.2 | 5.18 | 0.005 |
| 5.0 | 72.545 | 14.680 | 0.572 / 0.963 | 79.6% | 551.9 | 5511.28 | 5498.84 |
| 7.0 | 33.177 | 6.575 | 1.221 / 1.340 | 80.5% | 1166.8 | 157.74 | 148.75 |
| 9.0 | 79.886 | 9.265 | 0.490 / 1.362 | 61.2% | 2136.5 | 2621.81 | 2608.06 |

The 3.5 s row met the 150 ms latency reference and arrived in 25.636 s. The 4.0 s row traded higher P95 latency for 0.755 m minimum cylinder clearance, negligible mean slack and near-zero leftward deviation (minimum x −0.0565 m). The 7.0 s row gave the largest realized cylinder clearance in the baseline sweep, with materially higher latency and slack than the 3.0–4.0 s rows. Both clearances are offline surface-gap estimates from truth odometry, the cylinder record and the fixed wall map.

At 4.0, 5.0, 7.0 and 9.0 s, mean terminal sigma was 0.744, 1.281, 1.559 and 2.205 m. The corresponding required terminal center separations were 2.245, 3.395, 3.995 and 5.380 m. Terminal theta had already reached its cap of 5 by 3.0 s. The sharp increase in slack and latency begins at 5.0 s in these trajectories. Slack is sensitive to how long the robot encounters a wide forecast, which explains why its mean need not increase monotonically.

For the repository's per-step independent acceleration model with step h and duration T = Nh, the process-noise contribution to position variance is q_acc² h⁴ Σ(j + ½)² over j = 0 through N − 1. This equals q_acc² (hT³/3 − h³T/12). The propagated initial posterior supplies additional position and velocity uncertainty. At fixed h the leading process term scales with T³ in variance. The chance constraint expands required center separation with sigma, and persistent deficits enter the squared slack penalty. This explains the mechanism illustrated by the measured terminal values without treating the eight closed-loop paths as an isolated scaling experiment. [CV covariance implementation](../../prediction/kalman_filter.py) · [Chance constraint evaluation](../../integration/evaluation.py)

The selected 9.0 s run passed on its second identical-profile attempt. The first timed out at 450 wall seconds. This is a single selected run per horizon with different declared pacing profiles by group. [Sweep CSV](sweep_summary.csv) · [Sweep JSON](sweep_summary.json) · [9.0 s retry audit](n90_retry_history.json) · [Sweep execution log](sweep_execution.log)

## Optimization comparisons

The pairs below are shown as sweep reference → optimization. Objective values are averages over all logged result frames, including rejected results. The normalized values divide the exact cost by the number of horizon steps.

| Comparison | Arrival (sim s) | Min cylinder gap (m) | P95 solve (ms) | SLSQP success | Mean J total / N |
|---|---:|---:|---:|---:|---:|
| 4.0 s, 0.10 → 0.20 s step | 25.737 → 25.845 | 0.755 → 1.089 | 196.2 → 62.8 | 100.0% → 100.0% | 5.18 → 16.70 |
| 5.0 s, 0.10 → 0.20 s step | 72.545 → 30.546 | 0.572 → 1.429 | 551.9 → 91.8 | 79.6% → 83.2% | 5511.28 → 132.61 |
| 2.0 s, single → multiseed | 31.005 → 31.861 | 0.392 → 0.386 | 55.2 → 72.1 | 98.0% → 45.3% | 493.32 → 90.05 |

- **4.0 s coarse step.** Wall-clock speed improved at measured RTF 0.99933. The run gave larger realized cylinder clearance and nearly unchanged arrival time. Mean terminal sigma rose from 0.744 to 0.940 m and mean slack per step rose from 0.005 to 7.994.
- **5.0 s coarse step.** The lower solve time and shorter path (14.680 → 6.580 m) accompanied a much lower mean slack per step (5498.84 → 123.23). Mean terminal sigma was nearly unchanged at 1.280 m and required terminal clearance remained 3.395 m. The computation gain therefore coexisted with substantial forecast uncertainty. Keeping the same per-step q_acc while changing h changes accumulated process variance at a fixed T, and the path, forecast posteriors and pacing also changed. The pair shows real-time feasibility for this trial. It cannot isolate a universal discretization or uncertainty effect.
- **2.0 s multiseed.** The wrapper evaluated four seeds on the same frozen samples in each of 711 dynamic frames. It tried 566 alternative polishes, recorded eight guarded converged polishes and selected 27 right or left alternatives. The nominal solve produced a converged, accepted candidate in 694 of the 711 frames. The selected result counts as SLSQP success only when its selected candidate is a converged SLSQP result. The wrapper chose a strictly lower-cost guarded nominal candidate on 413 frames. The lower mean objective came with a slightly longer path (6.528 → 6.642 m), delayed arrival and higher P95 latency.

The first real-time 5.0 s attempt exposed a scheduling defect. An uncapped reserve from a previous slow solve could exceed the fresh-lidar window and prevent subsequent requests even while stopped. The isolated 0.20 s branch now bounds that preflight reserve, and the original prediction and lease expiry checks still apply. The unchanged-profile retry passed. For the selected 0.10 s multiseed run, the trace shows that every submitted request also fit the original reserve gate. [Optimization CSV](optimization_summary.csv) · [Optimization JSON](optimization_summary.json) · [Optimization execution log](optimization_execution.log) · [Pre-fix 5.0 s audit](diagnostics/opt_dt02_T5.0_N25_pre_reserve_fix/crossing/cost_verification.json)

## Figures

1. [Ground-truth trajectory overlays](figures/fig1_trajectory_overlay.png).
2. [Raw and step-normalized costs over simulation time](figures/fig2_cost_curves_over_time.png).
3. [Horizon trade-offs and the uncertainty mechanism](figures/fig3_horizon_tradeoff_and_mechanism.png).
4. [Matched optimization comparisons](figures/fig4_optimization_comparison.png).

## RViz videos

The packaged copies remove the RViz menu and status bars and preserve the viewport. Playback is 1.0× simulation time using the measured recording RTF. Each quad holds the final frames of shorter clips through the end of the longest clip. The complete original captures, including the 2.5 s trial, are in `runs/*/videos/crossing_rviz.mp4`. [Manifest and raw capture hashes](videos_manifest.json)

| Group | Individual videos |
|---|---|
| Advisor horizons | [3.0 s](videos/crossing_T3.0_N30_v0.28.mp4) · [5.0 s](videos/crossing_T5.0_N50_v0.28.mp4) · [7.0 s](videos/crossing_T7.0_N70_v0.28.mp4) · [9.0 s](videos/crossing_T9.0_N90_v0.28.mp4) |
| Reference and sweet spot | [2.0 s](videos/crossing_T2.0_N20_v0.28.mp4) · [3.5 s](videos/crossing_T3.5_N35_v0.28.mp4) · [4.0 s](videos/crossing_T4.0_N40_v0.28.mp4) |
| Optimizations | [4.0 s at dt=0.20 s](videos/opt_dt02_T4.0_N20_v0.28.mp4) · [5.0 s at dt=0.20 s](videos/opt_dt02_T5.0_N25_v0.28.mp4) · [2.0 s multiseed](videos/opt_multiseed_T2.0_N20_v0.28.mp4) |

[Advisor quad, 3.0 / 5.0 / 7.0 / 9.0 s](videos/crossing_quad_T3_T5_T7_T9_v0.28.mp4) · [Sweet-spot quad, 2.0 / 3.0 / 3.5 / 4.0 s](videos/crossing_quad_T2_T3_T3.5_T4_v0.28.mp4)

## Audit and reproduction

The 11 selected runs finished within the 0.10 m truth tolerance and above 0.02 m minimum cylinder and wall clearance. All 5,100 result frames passed the cost identity and the independent goal and control recomputation. The audit verifies all 54 protected hashes against the starting manifest and compares the staged and unstaged Git state with the starting snapshot. Round 3 added zero tracked edits. [Media and trial verification](media_verification.json) · [Protected hashes](protected_sha256.json) · [Isolation receipt](isolation_verification.json)

Run the [reproduction script](reproduce.sh) from this directory to rebuild derived outputs from the saved trials. It uses Python 3 with NumPy, PyYAML, Matplotlib and Pillow, plus FFmpeg and FFprobe. Use `--run-missing` to launch absent trials in the sourced ROS Humble environment on the X11 desktop. Saved trials and original video bytes are preserved. The trial runner rejects an existing output path by default.

```bash
./reproduce.sh
./reproduce.sh --run-missing
```
