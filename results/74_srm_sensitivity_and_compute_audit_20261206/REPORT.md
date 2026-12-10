# Offline SRM sensitivity and compute audit

Frozen mainline `0841bbeb49f18f0a405f744d948e733063c74faf`; Exp 72 and Exp 73 traces. No ROS or Gazebo was started. This is a single-step counterfactual study, not a closed-loop validation or an onboard-computer measurement.

## Findings for the paper and deployment

1. At the paper setting, the median adaptive risk term is small relative to the other **control-gradient norms** over these encounters: 1.58% overall and 0.30% in slack-active frames. That is consistent with the tiny median `no_srm` difference, but does **not** imply equivalence: 34.2% of frames differ in first input by more than 0.05, and 18.3% differ in terminal position by more than 5 cm. This provides a plausible mechanism for the Exp 72 aggregate similarity, not proof of its closed-loop cause.
2. Higher weights increase the risk gradient share. In this replay the median first-input difference from weight zero first exceeds 0.05 at weight 100; raw SLSQP convergence there is 75%, compared with 70.8% at weight 2. The high-weight outcomes include substantial control saturation and fallback effects. **No tested weight is established as both materially steering and reliably convergent.** In particular, greater separation from no-SRM is not proof that adaptive θ itself is responsible: the adaptive-versus-fixed-θ median remains near zero throughout this sweep.
3. With the baseline reference 0.50 m, all valid long-horizon result frames have at least one terminal obstacle with θ=5. Using 0.75 m reduces this terminal-frame fraction to 2.5%, 4.6%, and 7.9% for 3.0, 3.2, and 4.0 s respectively, on the *same recorded uncertainty distributions*. This analytic counterfactual changes the spectral weighting, not the saved trajectories or the chance-constraint inflation.
4. The compute results are from an AMD Ryzen 7 7745HX, single-thread BLAS, cold replay. Median wall time for M=16/32/48/64 is 51.7/47.3/53.4/53.9 ms; P95 is 78.4/76.5/113.3/90.0 ms. These noisy one-pass data do not show a monotonic speedup or predict a weaker onboard CPU. Measure on the target robot before choosing M or claiming real-time readiness.

## A. Same-state gradient and decision audit

Twenty-four adaptive Exp 72 cells contribute five matched request/result frames each, selected nearest offsets −2.8, −2.0, −1.4, −0.8 and 0.0 s from recorded CPA, inside the requested window. All have dynamic detections; the same request, effective speed limit, previous control, static geometry, posterior propagation (`q_acc=0.4`) and seed `20261032 + plan_id` are used. All variants use the adaptive cold SLSQP starting vector and identical frozen M=64 Monte Carlo draws. Every CSV row records the initial or returned-solution costs and gradient norms over the 40 control variables; the initial row's decision differences refer to the returned solutions.

| Adaptive returned solution | Frames | Median objective share: goal / control / weighted risk / slack | Median gradient norms: goal / control / weighted risk / slack | Median risk gradient share |
|---|---:|---|---|---:|
| All | 120 | 65.3% / 0.009% / 5.10% / 15.2% | 15.88 / 0.282 / 4.63 / 471.52 | 1.58% |
| Slack active | 100 | 34.6% / 0.012% / 3.01% / 61.9% | 18.36 / 0.459 / 4.63 / 2692.56 | 0.30% |
| Slack free | 20 | 91.8% / 0.002% / 8.15% / 0% | 15.25 / 0.029 / 4.63 / ≈0 | 23.72% |

Each component share is the median of framewise shares; medians need not add to 100%. Slack is active above `1e-6`. The gradient share is the risk norm divided by the *sum of component norms*, not the norm of their vector sum. Slack is eliminated in the online problem; its control gradient includes the exact derivative of active condensed slack. Initial and solution results, along with nominal/impaired and slack splits, are in `study_a_same_state_audit.csv` and `study_a_summary.json`.

| Variant vs adaptive | Median / P90 ‖Δu₀‖ | Median / P90 terminal shift (m) | ‖Δu₀‖ > 0.05 | Terminal shift > 0.05 m |
|---|---:|---:|---:|---:|
| θ=0 | 0.000046 / 0.284 | 0.000329 / 0.0358 | 25.8% | 5.8% |
| θ=5 | 0.000025 / 0.344 | 0.000187 / 0.0227 | 25.0% | 2.5% |
| no SRM | 0.000027 / 1.433 | 0.001747 / 0.1094 | 34.2% | 18.3% |

The norm combines acceleration and angular velocity with different physical units, as requested; its threshold is a diagnostic, not a physical distance. Differences include constrained solutions and guarded fallbacks; 84/120 adaptive solves reported raw SLSQP success in this cold, no-deadline replay. A nonzero difference does not by itself prove a more desirable or safe plan.

## B. Weight and reference sensitivity

Two Study A frames per cell, nearest −2.0 and −0.8 s, give 48 frames. The table uses adaptive solutions; the CSV contains all three θ variants, slack-free distributions, P90 pairwise differences, clearance, raw risk, retries and times. The no-SRM comparator is weight zero at the same state.

| Risk weight | Median risk gradient share | Median ‖Δu₀‖ vs weight 0 | P90 ‖Δu₀‖ vs weight 0 | Median terminal shift (m) | Raw SLSQP success | Accepted |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 0% | 0 | 0 | 0 | 75.0% | 81.3% |
| 2 | 1.83% | 0.0000003 | 1.436 | 0.00175 | 70.8% | 81.3% |
| 5 | 4.46% | 0.0000038 | 2.919 | 0.00223 | 75.0% | 79.2% |
| 10 | 8.55% | 0.000062 | 3.000 | 0.00989 | 77.1% | 81.3% |
| 25 | 18.99% | 0.0362 | 3.000 | 0.0199 | 72.9% | 81.3% |
| 50 | 31.96% | 0.0398 | 3.000 | 0.0143 | 75.0% | 81.3% |
| 100 | 48.45% | 0.0991 | 3.000 | 0.0713 | 75.0% | 79.2% |

Risk-share, control, and trajectory changes are descriptive, not monotonic guarantees. A large P90 can arise from the bounded input, different local minima, constraint activation or fallback. The cold forced-start protocol and disabled deadline differ from the recorded warm-started online worker, so convergence percentages are not Exp 72 online rates. Solver candidate/guard setup occurs before the common vector is supplied to SLSQP and can differ by variant; guard and fallback decisions are therefore part of the measured outcomes, not controlled away.

For the reference sweep, all valid Exp 73 result/obstacle/knot σ values were read from the traces. Saturation of **all entries** uses pooled obstacle-knot values; terminal saturation uses the fraction of valid result frames with at least one saturated terminal obstacle, matching the Exp 73 frame definition. Dynamic range is pooled P90−P10 of θ. Exact values for all five references are in `study_b_sigma_ref_sweep.csv`.

| Horizon | Terminal saturation, ref 0.25 / 0.35 / 0.50 / 0.75 / 1.00 m |
|---|---|
| 2.0 s | 100.0% / 2.83% / 1.54% / 1.08% / 0.98% |
| 3.0 s | 100% / 100% / 100% / 2.54% / 1.89% |
| 3.2 s | 100% / 100% / 100% / 4.57% / 3.53% |
| 4.0 s | 100% / 100% / 100% / 7.92% / 2.94% |

## C. Horizon collapse and three unsafe crossings

For each of the 80 physical knots, `study_c_horizon_collapse.csv` gives the pooled median σ and θ, saturation fraction and exact M=64 upper-quartile weight, calculated with `risk/spectral_risk.py`. Uniform θ=0 places 25.0% in the upper quartile; θ=5 places 71.8335%. On the median θ profile, the first saturated knot and fraction of the 20 knots at or after saturation are:

| Horizon | First saturated lookahead (s) | Saturated knots | Pooled saturated obstacle-knot entries |
|---|---:|---:|---:|
| 2.0 | none | 0/20 | 0.91% |
| 3.0 | 3.0 | 1/20 | 7.32% |
| 3.2 | 3.0 | 2/20 | 13.20% |
| 4.0 | 3.1 | 4/20 | 22.45% |

The first-saturated knot is a pooled median-profile statement, not a claim that every obstacle saturates there. Nonuniform intervals make knot fractions different from physical duration fractions. `study_c_collapse_summary.json` also reports an interval-weighted approximation and its convention.

| Impaired crossing | Minimum circle gap (m) | Mean slack cost / N | Final status 8 / retry count | Accepted | First status 8 or retry relative to CPA | Speed 0.1 s before first observed overlap |
|---|---:|---:|---:|---:|---:|---:|
| seed 00, 3.0 s | −0.095 | 3265.9 | 45 / 55 | 80.6% | −6.70 s | 0.00013 m/s |
| seed 00, 3.2 s | −0.104 | 5275.4 | 68 / 108 | 62.8% | −6.47 s | 0.00047 m/s |
| seed 01, 4.0 s | −0.101 | 4917.6 | 66 / 137 | 71.2% | −24.49 s | 0.00024 m/s |
| seed 00, 2.0 s | +0.455 | 0.833 | 0 / 0 | 100% | none | no overlap |
| seed 01, 2.0 s | +0.705 | 0.340 | 0 / 0 | 100% | none | no overlap |

The first overlap is the first recorded odometry sample with interpolated supported obstacle truth at circle separation below 0.5 m; it is an observed geometric overlap, not an independently measured impact instant. The robot was effectively stationary 0.1 s before it in all three cases. First detectable slack was present early in these longer-horizon plans, including immediately on the two seed-00 trials. Early status-8 events, large slack, low acceptance and later overlap are associated observations; these data do not identify a unique failure cause. Complete onset stamps and safe counterparts are in `study_c_exp73_forensics.json`.

## D. Single-thread cold compute and fidelity

Sixty frames comprise 20 crossing, 20 dual frames with exactly two dynamic detections, and 20 mixed-scene frames; they are sampled across the available matched cells and encounter offsets. Three solves warm up the process, followed by one solve per frame and M. BLAS thread counts were set to one. Wall timing covers engine setup, context preparation, guarding and the complete offline solve; it excludes ROS and uses a disabled solver deadline. Thus it is useful for relative offline comparison on this host, not a measurement of online worker latency or weaker hardware. The solver's reported internal clock is disabled for deterministic no-deadline counterfactuals; wall time is measured independently.

| M | P50 / P95 / max wall time (ms) | Raw convergence / acceptance | Median / P95 ‖Δu₀‖ vs M=64 | Median / P95 terminal shift (m) | Median / P95 relative raw-risk difference |
|---:|---|---|---|---|---|
| 16 | 51.7 / 78.4 / 108.4 | 78.3% / 83.3% | 0.000062 / 0.0587 | 0.000312 / 0.00583 | 2.14% / 7.11% |
| 32 | 47.3 / 76.5 / 119.8 | 75.0% / 83.3% | 0.000039 / 0.0629 | 0.000165 / 0.00738 | 1.31% / 4.81% |
| 48 | 53.4 / 113.3 / 296.0 | 76.7% / 83.3% | 0.000065 / 0.0544 | 0.000152 / 0.00619 | 1.20% / 4.03% |
| 64 | 53.9 / 90.0 / 181.8 | 76.7% / 83.3% | 0 / 0 | 0 / 0 | 0 / 0 |

Raw-risk difference compares each returned plan's own risk estimate with the M=64 returned plan and estimate. It combines sample and trajectory changes; it is not a fixed-plan Monte Carlo error estimate. Scenario-specific results are in `study_d_compute_benchmark.csv`; samples at different M are deterministic for each seed but are not guaranteed nested. One repetition cannot reliably rank close latency distributions.

## Recommendations and limitations

- Round 4: run controlled closed-loop matched trials at baseline and candidate weights, including a no-SRM comparator, fixed θ controls, acceptance, retry, deadline and physical-clearance outcomes. The measured λ=100 contrast is a diagnostic candidate, not a recommended deployed setting.
- Evaluate `sigma_ref=0.75` as a separate factorial variable at longer horizons, keeping chance constraints fixed and checking whether adaptive-versus-fixed-θ decisions separate. Reassess calibration and safety before use.
- Instrument first constraint intrusion, guarded-candidate selection, prediction error and stopping/obstacle motion around the three failure patterns. The stationary robot finding calls for studying obstacle behavior after the robot stops, not just braking onset.
- Round 5: benchmark on the actual onboard computer under realistic thermal, CPU-load and online-deadline conditions, repeat frames and sample orders, then validate M and fallback behavior closed-loop. The offline benchmark alone does not establish deployment readiness.

Fifteen recorded Exp 72 frames reproduced logged cost components to maximum absolute error `9.095e-13` and θ exactly; ten sampled counterfactuals also had identical frozen MC sample hashes across variants. Ten total-objective directional derivative checks passed. All request/result state stamps matched. `verification.json` records counts, image dimensions and the empty tracked diff. Traces, exact frame selection, raw results, scripts and all tables are preserved beside this report. Offline replay omits perception evolution, asynchronous deadlines, controller history and closed-loop error accumulation; the logged traces are observational and the 24 cells are not independent repeated measurements within each frame group.
