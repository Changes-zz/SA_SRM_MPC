# Real-time paired horizon comparison

Baseline: `v2.0-paper-base` (`0841bbe`); 20 controls with two inputs each, exact 0.10 s CV substeps. Receipts: 5/56; trials with validity errors: 0. All trial rows, including failed or unsafe trials, remain in the dataset.

## Descriptive results

| Group | Horizon | Safe arrival (Wilson 95% CI) | Front / classified crossings | Cylinder gap (m) | Arrival (s) | Slack / N | SLSQP success | Worker P95 (ms) | RTF |
|---|---|---|---|---:|---:|---:|---:|---:|---:|
| crossing nominal | T2.0_u010 | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| crossing nominal | T3.0_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| crossing nominal | T3.2_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| crossing nominal | T4.0_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| crossing impaired | T2.0_u010 | 1/1 (0.207–1.000) | 1/1 | 0.455 | 22.025 | 0.833 | 1.000 | 50.040 | 0.998 |
| crossing impaired | T3.0_nu | 0/1 (0.000–0.793) | 1/1 | -0.095 | 40.801 | 3265.872 | 0.716 | 78.716 | 1.000 |
| crossing impaired | T3.2_nu | 0/1 (0.000–0.793) | 1/1 | -0.104 | 45.651 | 5275.405 | 0.571 | 79.157 | 1.078 |
| crossing impaired | T4.0_nu | 1/1 (0.207–1.000) | 1/1 | 0.617 | 24.549 | 2859.788 | 0.850 | 78.432 | 1.130 |
| crossing pooled | T2.0_u010 | 1/1 (0.207–1.000) | 1/1 | 0.455 | 22.025 | 0.833 | 1.000 | 50.040 | 0.998 |
| crossing pooled | T3.0_nu | 0/1 (0.000–0.793) | 1/1 | -0.095 | 40.801 | 3265.872 | 0.716 | 78.716 | 1.000 |
| crossing pooled | T3.2_nu | 0/1 (0.000–0.793) | 1/1 | -0.104 | 45.651 | 5275.405 | 0.571 | 79.157 | 1.078 |
| crossing pooled | T4.0_nu | 1/1 (0.207–1.000) | 1/1 | 0.617 | 24.549 | 2859.788 | 0.850 | 78.432 | 1.130 |
| dual nominal | T2.0_u010 | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| dual nominal | T3.0_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| dual nominal | T3.2_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| dual nominal | T4.0_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| mixed nominal | T2.0_u010 | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| mixed nominal | T3.0_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| mixed nominal | T3.2_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| mixed nominal | T4.0_nu | 0/0 (—–—) | 0/0 | — | — | — | — | — | — |
| overall | T2.0_u010 | 1/1 (0.207–1.000) | 1/1 | 0.455 | 22.025 | 0.833 | 1.000 | 50.040 | 0.998 |
| overall | T3.0_nu | 0/1 (0.000–0.793) | 1/1 | -0.095 | 40.801 | 3265.872 | 0.716 | 78.716 | 1.000 |
| overall | T3.2_nu | 0/1 (0.000–0.793) | 1/1 | -0.104 | 45.651 | 5275.405 | 0.571 | 79.157 | 1.078 |
| overall | T4.0_nu | 1/1 (0.207–1.000) | 1/1 | 0.617 | 24.549 | 2859.788 | 0.850 | 78.432 | 1.130 |

Front rate uses only determinate crossing-plane sides; non-crossings and low obstacle speed remain separately recorded. `arrival_s` averages observed arrivals only; `time_penalized_s` assigns 90 s to every unsuccessful or unsafe trial. Uncertainty profiles pool all obstacle entries, while summary values and inference use trials as units.

## Paired deltas

Each row is treatment minus 2.0 s. Bootstrap resamples matched trial cells 10,000 times; Holm adjustment is across the three horizons within each metric and group. Missing or indeterminate measurements are excluded only from the corresponding metric, and matched counts are reported.

| Group | Metric | Horizon | Matched n | Mean delta | Bootstrap 95% CI | Wilcoxon p | Holm p |
|---|---|---|---:|---:|---|---:|---:|
| crossing nominal | safe_arrival | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | safe_arrival | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | safe_arrival | T4.0_nu | 0 | — | — to — | — | — |
| crossing nominal | front_pass | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | front_pass | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | front_pass | T4.0_nu | 0 | — | — to — | — | — |
| crossing nominal | min_circle_gap_m | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | min_circle_gap_m | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | min_circle_gap_m | T4.0_nu | 0 | — | — to — | — | — |
| crossing nominal | time_penalized_s | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | time_penalized_s | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | time_penalized_s | T4.0_nu | 0 | — | — to — | — | — |
| crossing nominal | mean_slack_per_step | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | mean_slack_per_step | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | mean_slack_per_step | T4.0_nu | 0 | — | — to — | — | — |
| crossing nominal | raw_slsqp_success_fraction | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | raw_slsqp_success_fraction | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | raw_slsqp_success_fraction | T4.0_nu | 0 | — | — to — | — | — |
| crossing nominal | worker_p95_ms | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | worker_p95_ms | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | worker_p95_ms | T4.0_nu | 0 | — | — to — | — | — |
| crossing nominal | theta_saturation_terminal_pct | T3.0_nu | 0 | — | — to — | — | — |
| crossing nominal | theta_saturation_terminal_pct | T3.2_nu | 0 | — | — to — | — | — |
| crossing nominal | theta_saturation_terminal_pct | T4.0_nu | 0 | — | — to — | — | — |
| crossing impaired | safe_arrival | T3.0_nu | 1 | -1.000 | -1.000 to -1.000 | 1.000 | 1.000 |
| crossing impaired | safe_arrival | T3.2_nu | 1 | -1.000 | -1.000 to -1.000 | 1.000 | 1.000 |
| crossing impaired | safe_arrival | T4.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing impaired | front_pass | T3.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing impaired | front_pass | T3.2_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing impaired | front_pass | T4.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing impaired | min_circle_gap_m | T3.0_nu | 1 | -0.550 | -0.550 to -0.550 | 1.000 | 1.000 |
| crossing impaired | min_circle_gap_m | T3.2_nu | 1 | -0.559 | -0.559 to -0.559 | 1.000 | 1.000 |
| crossing impaired | min_circle_gap_m | T4.0_nu | 1 | 0.163 | 0.163 to 0.163 | 1.000 | 1.000 |
| crossing impaired | time_penalized_s | T3.0_nu | 1 | 67.975 | 67.975 to 67.975 | 1.000 | 1.000 |
| crossing impaired | time_penalized_s | T3.2_nu | 1 | 67.975 | 67.975 to 67.975 | 1.000 | 1.000 |
| crossing impaired | time_penalized_s | T4.0_nu | 1 | 2.524 | 2.524 to 2.524 | 1.000 | 1.000 |
| crossing impaired | mean_slack_per_step | T3.0_nu | 1 | 3265.039 | 3265.039 to 3265.039 | 1.000 | 1.000 |
| crossing impaired | mean_slack_per_step | T3.2_nu | 1 | 5274.572 | 5274.572 to 5274.572 | 1.000 | 1.000 |
| crossing impaired | mean_slack_per_step | T4.0_nu | 1 | 2858.954 | 2858.954 to 2858.954 | 1.000 | 1.000 |
| crossing impaired | raw_slsqp_success_fraction | T3.0_nu | 1 | -0.284 | -0.284 to -0.284 | 1.000 | 1.000 |
| crossing impaired | raw_slsqp_success_fraction | T3.2_nu | 1 | -0.429 | -0.429 to -0.429 | 1.000 | 1.000 |
| crossing impaired | raw_slsqp_success_fraction | T4.0_nu | 1 | -0.150 | -0.150 to -0.150 | 1.000 | 1.000 |
| crossing impaired | worker_p95_ms | T3.0_nu | 1 | 28.677 | 28.677 to 28.677 | 1.000 | 1.000 |
| crossing impaired | worker_p95_ms | T3.2_nu | 1 | 29.117 | 29.117 to 29.117 | 1.000 | 1.000 |
| crossing impaired | worker_p95_ms | T4.0_nu | 1 | 28.392 | 28.392 to 28.392 | 1.000 | 1.000 |
| crossing impaired | theta_saturation_terminal_pct | T3.0_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| crossing impaired | theta_saturation_terminal_pct | T3.2_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| crossing impaired | theta_saturation_terminal_pct | T4.0_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| crossing pooled | safe_arrival | T3.0_nu | 1 | -1.000 | -1.000 to -1.000 | 1.000 | 1.000 |
| crossing pooled | safe_arrival | T3.2_nu | 1 | -1.000 | -1.000 to -1.000 | 1.000 | 1.000 |
| crossing pooled | safe_arrival | T4.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing pooled | front_pass | T3.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing pooled | front_pass | T3.2_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing pooled | front_pass | T4.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing pooled | min_circle_gap_m | T3.0_nu | 1 | -0.550 | -0.550 to -0.550 | 1.000 | 1.000 |
| crossing pooled | min_circle_gap_m | T3.2_nu | 1 | -0.559 | -0.559 to -0.559 | 1.000 | 1.000 |
| crossing pooled | min_circle_gap_m | T4.0_nu | 1 | 0.163 | 0.163 to 0.163 | 1.000 | 1.000 |
| crossing pooled | time_penalized_s | T3.0_nu | 1 | 67.975 | 67.975 to 67.975 | 1.000 | 1.000 |
| crossing pooled | time_penalized_s | T3.2_nu | 1 | 67.975 | 67.975 to 67.975 | 1.000 | 1.000 |
| crossing pooled | time_penalized_s | T4.0_nu | 1 | 2.524 | 2.524 to 2.524 | 1.000 | 1.000 |
| crossing pooled | mean_slack_per_step | T3.0_nu | 1 | 3265.039 | 3265.039 to 3265.039 | 1.000 | 1.000 |
| crossing pooled | mean_slack_per_step | T3.2_nu | 1 | 5274.572 | 5274.572 to 5274.572 | 1.000 | 1.000 |
| crossing pooled | mean_slack_per_step | T4.0_nu | 1 | 2858.954 | 2858.954 to 2858.954 | 1.000 | 1.000 |
| crossing pooled | raw_slsqp_success_fraction | T3.0_nu | 1 | -0.284 | -0.284 to -0.284 | 1.000 | 1.000 |
| crossing pooled | raw_slsqp_success_fraction | T3.2_nu | 1 | -0.429 | -0.429 to -0.429 | 1.000 | 1.000 |
| crossing pooled | raw_slsqp_success_fraction | T4.0_nu | 1 | -0.150 | -0.150 to -0.150 | 1.000 | 1.000 |
| crossing pooled | worker_p95_ms | T3.0_nu | 1 | 28.677 | 28.677 to 28.677 | 1.000 | 1.000 |
| crossing pooled | worker_p95_ms | T3.2_nu | 1 | 29.117 | 29.117 to 29.117 | 1.000 | 1.000 |
| crossing pooled | worker_p95_ms | T4.0_nu | 1 | 28.392 | 28.392 to 28.392 | 1.000 | 1.000 |
| crossing pooled | theta_saturation_terminal_pct | T3.0_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| crossing pooled | theta_saturation_terminal_pct | T3.2_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| crossing pooled | theta_saturation_terminal_pct | T4.0_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| overall | safe_arrival | T3.0_nu | 1 | -1.000 | -1.000 to -1.000 | 1.000 | 1.000 |
| overall | safe_arrival | T3.2_nu | 1 | -1.000 | -1.000 to -1.000 | 1.000 | 1.000 |
| overall | safe_arrival | T4.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| overall | front_pass | T3.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| overall | front_pass | T3.2_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| overall | front_pass | T4.0_nu | 1 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| overall | min_circle_gap_m | T3.0_nu | 1 | -0.550 | -0.550 to -0.550 | 1.000 | 1.000 |
| overall | min_circle_gap_m | T3.2_nu | 1 | -0.559 | -0.559 to -0.559 | 1.000 | 1.000 |
| overall | min_circle_gap_m | T4.0_nu | 1 | 0.163 | 0.163 to 0.163 | 1.000 | 1.000 |
| overall | time_penalized_s | T3.0_nu | 1 | 67.975 | 67.975 to 67.975 | 1.000 | 1.000 |
| overall | time_penalized_s | T3.2_nu | 1 | 67.975 | 67.975 to 67.975 | 1.000 | 1.000 |
| overall | time_penalized_s | T4.0_nu | 1 | 2.524 | 2.524 to 2.524 | 1.000 | 1.000 |
| overall | mean_slack_per_step | T3.0_nu | 1 | 3265.039 | 3265.039 to 3265.039 | 1.000 | 1.000 |
| overall | mean_slack_per_step | T3.2_nu | 1 | 5274.572 | 5274.572 to 5274.572 | 1.000 | 1.000 |
| overall | mean_slack_per_step | T4.0_nu | 1 | 2858.954 | 2858.954 to 2858.954 | 1.000 | 1.000 |
| overall | raw_slsqp_success_fraction | T3.0_nu | 1 | -0.284 | -0.284 to -0.284 | 1.000 | 1.000 |
| overall | raw_slsqp_success_fraction | T3.2_nu | 1 | -0.429 | -0.429 to -0.429 | 1.000 | 1.000 |
| overall | raw_slsqp_success_fraction | T4.0_nu | 1 | -0.150 | -0.150 to -0.150 | 1.000 | 1.000 |
| overall | worker_p95_ms | T3.0_nu | 1 | 28.677 | 28.677 to 28.677 | 1.000 | 1.000 |
| overall | worker_p95_ms | T3.2_nu | 1 | 29.117 | 29.117 to 29.117 | 1.000 | 1.000 |
| overall | worker_p95_ms | T4.0_nu | 1 | 28.392 | 28.392 to 28.392 | 1.000 | 1.000 |
| overall | theta_saturation_terminal_pct | T3.0_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| overall | theta_saturation_terminal_pct | T3.2_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |
| overall | theta_saturation_terminal_pct | T4.0_nu | 1 | 100.000 | 100.000 to 100.000 | 1.000 | 1.000 |

## Interpretation

The front-passing result is determined from the crossing-plane sign and should be read alongside CPA-side signs and the non-crossing count; see `trial_metrics.csv`. The paired crossing rows above show the observed direction and uncertainty of any change. Small matched samples limit resolution.

The CV profiles show how the propagated posterior variance raises the chance-constraint required center separation. The saturation summaries quantify when the configured adaptive θ reaches its 5.0 ceiling. Slack and solver timing in the tables are observed closed-loop associations and do not by themselves establish a causal mechanism.

The practical operating choice should balance the paired crossing effect, safety, and worker P95/RTF rather than select a horizon from one outcome alone; the measurements above and `fig3` provide that comparison.

## Verification and limitations

Tracked files unchanged: True; validity errors: 0; smoke and mathematical details are in `preflight_passed.json` and `smoke_verification.json`. Ground-truth CPA uses piecewise-linear interpolation and a centered 0.4 s velocity secant; crossing-plane passage is upward only. Clearance uses the fixed disc geometry and the user-specified nominal obstacle radius. See per-trial logs for failures and complete matrices.

## Direct answers

**Front passing.** Crossing-plane front counts, among determinate passages, were T2.0_u010: 1/1, T3.0_nu: 1/1, T3.2_nu: 1/1, T4.0_nu: 1/1. The paired front-pass deltas and matched sample sizes are reported above; indeterminate or absent crossings are not silently classified as rear yields.
**Inflation and saturation.** Across all trials the mean per-trial terminal σ medians (m) were T2.0_u010: 0.325, T3.0_nu: 0.521, T3.2_nu: 0.564, T4.0_nu: 0.743; corresponding terminal θ saturation fractions (%) were T2.0_u010: 0.000, T3.0_nu: 100.000, T3.2_nu: 100.000, T4.0_nu: 100.000. The profiles report pooled-entry medians and P90, and the tables report associated slack and solver measurements.
**Operating tradeoff.** Under a descriptive rule requiring mean trial worker P95 below 85 ms and mean active RTF at least 0.99, then ranking pooled crossing horizons by safe-arrival rate, classified front-passing rate, and worker P95, the observed choice is T2.0_u010. This ranking is descriptive, not a claim of statistical superiority; the paired intervals and small samples should guide any deployment decision.
