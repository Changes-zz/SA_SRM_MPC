# Real-time paired horizon comparison

Baseline: `v2.0-paper-base` (`0841bbe`); 20 controls with two inputs each, exact 0.10 s CV substeps. Receipts: 56/56; trials with validity errors: 0. All trial rows, including failed or unsafe trials, remain in the dataset.

## Descriptive results

| Group | Horizon | Safe arrival (Wilson 95% CI) | Front / classified crossings | Cylinder gap (m) | Arrival (s) | Slack / N | SLSQP success | Worker P95 (ms) | Active RTF |
|---|---|---|---|---:|---:|---:|---:|---:|---:|
| crossing nominal | T2.0_u010 | 6/6 (0.610–1.000) | 5/6 | 0.530 | 27.048 | 135.133 | 0.960 | 53.880 | 1.000 |
| crossing nominal | T3.0_nu | 6/6 (0.610–1.000) | 3/5 | 0.558 | 29.174 | 115.797 | 0.893 | 69.669 | 1.000 |
| crossing nominal | T3.2_nu | 6/6 (0.610–1.000) | 4/5 | 0.559 | 30.835 | 134.484 | 0.889 | 71.479 | 1.000 |
| crossing nominal | T4.0_nu | 6/6 (0.610–1.000) | 3/5 | 0.671 | 31.500 | 104.580 | 0.866 | 71.278 | 0.999 |
| crossing impaired | T2.0_u010 | 4/4 (0.510–1.000) | 3/4 | 0.670 | 26.575 | 0.763 | 0.995 | 47.994 | 0.999 |
| crossing impaired | T3.0_nu | 3/4 (0.301–0.954) | 3/4 | 0.435 | 29.745 | 1056.130 | 0.877 | 74.316 | 1.000 |
| crossing impaired | T3.2_nu | 3/4 (0.301–0.954) | 3/4 | 0.462 | 37.570 | 1710.397 | 0.825 | 73.464 | 1.000 |
| crossing impaired | T4.0_nu | 3/4 (0.301–0.954) | 2/4 | 0.411 | 38.998 | 2544.492 | 0.782 | 78.724 | 1.000 |
| crossing pooled | T2.0_u010 | 10/10 (0.722–1.000) | 8/10 | 0.586 | 26.859 | 81.385 | 0.974 | 51.526 | 0.999 |
| crossing pooled | T3.0_nu | 9/10 (0.596–0.982) | 6/9 | 0.509 | 29.402 | 491.930 | 0.887 | 71.528 | 1.000 |
| crossing pooled | T3.2_nu | 9/10 (0.596–0.982) | 7/9 | 0.520 | 33.529 | 764.849 | 0.863 | 72.273 | 1.000 |
| crossing pooled | T4.0_nu | 9/10 (0.596–0.982) | 5/9 | 0.567 | 34.499 | 1080.545 | 0.833 | 74.256 | 0.999 |
| dual nominal | T2.0_u010 | 2/2 (0.342–1.000) | 0/0 | 0.631 | 30.904 | 0.051 | 0.961 | 64.647 | 1.000 |
| dual nominal | T3.0_nu | 2/2 (0.342–1.000) | 0/0 | 0.566 | 32.938 | 17.765 | 0.877 | 77.956 | 1.000 |
| dual nominal | T3.2_nu | 2/2 (0.342–1.000) | 0/0 | 0.620 | 33.352 | 575.031 | 0.827 | 78.689 | 1.000 |
| dual nominal | T4.0_nu | 2/2 (0.342–1.000) | 0/0 | 0.346 | 38.221 | 615.911 | 0.843 | 78.722 | 1.000 |
| mixed nominal | T2.0_u010 | 2/2 (0.342–1.000) | 0/2 | 0.294 | 31.408 | 58.989 | 0.929 | 58.228 | 1.000 |
| mixed nominal | T3.0_nu | 2/2 (0.342–1.000) | 0/2 | 0.322 | 31.208 | 45.437 | 0.966 | 62.571 | 1.000 |
| mixed nominal | T3.2_nu | 2/2 (0.342–1.000) | 1/2 | 0.371 | 28.010 | 1062.639 | 0.947 | 64.662 | 1.000 |
| mixed nominal | T4.0_nu | 2/2 (0.342–1.000) | 1/2 | 0.594 | 26.455 | 90.740 | 0.946 | 70.505 | 1.000 |
| overall | T2.0_u010 | 14/14 (0.785–1.000) | 8/12 | 0.551 | 28.086 | 66.566 | 0.966 | 54.358 | 1.000 |
| overall | T3.0_nu | 13/14 (0.685–0.987) | 6/11 | 0.490 | 30.165 | 360.408 | 0.897 | 71.166 | 1.000 |
| overall | T3.2_nu | 13/14 (0.685–0.987) | 8/11 | 0.513 | 32.715 | 780.274 | 0.870 | 72.102 | 1.000 |
| overall | T4.0_nu | 13/14 (0.685–0.987) | 6/11 | 0.539 | 33.882 | 872.768 | 0.850 | 74.358 | 1.000 |

Front rate uses only determinate crossing-plane sides; non-crossings and low obstacle speed remain separately recorded. `arrival_s` averages observed arrivals only; `time_penalized_s` assigns 90 s to every unsuccessful or unsafe trial. Uncertainty profiles pool all obstacle entries, while summary values and inference use trials as units.

## Paired deltas

Each row is treatment minus 2.0 s. Bootstrap resamples matched trial cells 10,000 times; Holm adjustment is across the three horizons within each metric and group. Missing or indeterminate measurements are excluded only from the corresponding metric, and matched counts are reported.

| Group | Metric | Horizon | Matched n | Mean delta | Bootstrap 95% CI | Wilcoxon p | Holm p |
|---|---|---|---:|---:|---|---:|---:|
| crossing nominal | safe_arrival | T3.0_nu | 6 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing nominal | safe_arrival | T3.2_nu | 6 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing nominal | safe_arrival | T4.0_nu | 6 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing nominal | front_pass | T3.0_nu | 5 | -0.200 | -0.600 to 0.000 | 0.317 | 0.952 |
| crossing nominal | front_pass | T3.2_nu | 5 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing nominal | front_pass | T4.0_nu | 5 | -0.200 | -0.600 to 0.000 | 0.317 | 0.952 |
| crossing nominal | min_circle_gap_m | T3.0_nu | 6 | 0.028 | -0.117 to 0.142 | 0.562 | 1.000 |
| crossing nominal | min_circle_gap_m | T3.2_nu | 6 | 0.029 | -0.159 to 0.184 | 0.844 | 1.000 |
| crossing nominal | min_circle_gap_m | T4.0_nu | 6 | 0.140 | -0.058 to 0.347 | 0.438 | 1.000 |
| crossing nominal | time_penalized_s | T3.0_nu | 6 | 2.126 | -7.290 to 11.251 | 0.688 | 0.875 |
| crossing nominal | time_penalized_s | T3.2_nu | 6 | 3.787 | -4.342 to 12.001 | 0.438 | 0.875 |
| crossing nominal | time_penalized_s | T4.0_nu | 6 | 4.452 | -3.763 to 13.203 | 0.219 | 0.656 |
| crossing nominal | mean_slack_per_step | T3.0_nu | 6 | -19.336 | -57.164 to 8.424 | 1.000 | 1.000 |
| crossing nominal | mean_slack_per_step | T3.2_nu | 6 | -0.649 | -275.733 to 234.652 | 1.000 | 1.000 |
| crossing nominal | mean_slack_per_step | T4.0_nu | 6 | -30.553 | -170.082 to 76.392 | 1.000 | 1.000 |
| crossing nominal | raw_slsqp_success_fraction | T3.0_nu | 6 | -0.067 | -0.142 to 0.010 | 0.138 | 0.414 |
| crossing nominal | raw_slsqp_success_fraction | T3.2_nu | 6 | -0.072 | -0.131 to -0.012 | 0.156 | 0.414 |
| crossing nominal | raw_slsqp_success_fraction | T4.0_nu | 6 | -0.094 | -0.171 to -0.006 | 0.156 | 0.414 |
| crossing nominal | worker_p95_ms | T3.0_nu | 6 | 15.789 | 1.616 to 29.652 | 0.094 | 0.281 |
| crossing nominal | worker_p95_ms | T3.2_nu | 6 | 17.600 | 4.788 to 30.211 | 0.094 | 0.281 |
| crossing nominal | worker_p95_ms | T4.0_nu | 6 | 17.398 | 2.235 to 31.359 | 0.094 | 0.281 |
| crossing nominal | theta_saturation_terminal_pct | T3.0_nu | 6 | 99.313 | 97.938 to 100.000 | 0.031 | 0.094 |
| crossing nominal | theta_saturation_terminal_pct | T3.2_nu | 6 | 99.313 | 97.938 to 100.000 | 0.031 | 0.094 |
| crossing nominal | theta_saturation_terminal_pct | T4.0_nu | 6 | 99.313 | 97.938 to 100.000 | 0.031 | 0.094 |
| crossing impaired | safe_arrival | T3.0_nu | 4 | -0.250 | -0.750 to 0.000 | 0.317 | 0.952 |
| crossing impaired | safe_arrival | T3.2_nu | 4 | -0.250 | -0.750 to 0.000 | 0.317 | 0.952 |
| crossing impaired | safe_arrival | T4.0_nu | 4 | -0.250 | -0.750 to 0.000 | 0.317 | 0.952 |
| crossing impaired | front_pass | T3.0_nu | 4 | 0.000 | 0.000 to 0.000 | 1.000 | 1.000 |
| crossing impaired | front_pass | T3.2_nu | 4 | 0.000 | -0.750 to 0.750 | 1.000 | 1.000 |
| crossing impaired | front_pass | T4.0_nu | 4 | -0.250 | -0.750 to 0.000 | 0.317 | 0.952 |
| crossing impaired | min_circle_gap_m | T3.0_nu | 4 | -0.236 | -0.436 to -0.036 | 0.250 | 0.750 |
| crossing impaired | min_circle_gap_m | T3.2_nu | 4 | -0.209 | -0.496 to 0.078 | 0.375 | 0.750 |
| crossing impaired | min_circle_gap_m | T4.0_nu | 4 | -0.259 | -0.744 to 0.225 | 0.625 | 0.750 |
| crossing impaired | time_penalized_s | T3.0_nu | 4 | 15.469 | -12.755 to 52.432 | 0.625 | 1.000 |
| crossing impaired | time_penalized_s | T3.2_nu | 4 | 22.081 | -1.445 to 52.450 | 0.375 | 1.000 |
| crossing impaired | time_penalized_s | T4.0_nu | 4 | 21.629 | -4.735 to 50.566 | 0.375 | 1.000 |
| crossing impaired | mean_slack_per_step | T3.0_nu | 4 | 1055.367 | 114.074 to 2506.277 | 0.250 | 0.375 |
| crossing impaired | mean_slack_per_step | T3.2_nu | 4 | 1709.634 | 268.785 to 4117.144 | 0.125 | 0.375 |
| crossing impaired | mean_slack_per_step | T4.0_nu | 4 | 2543.729 | 1199.356 to 4113.189 | 0.125 | 0.375 |
| crossing impaired | raw_slsqp_success_fraction | T3.0_nu | 4 | -0.117 | -0.234 to -0.017 | 0.250 | 0.375 |
| crossing impaired | raw_slsqp_success_fraction | T3.2_nu | 4 | -0.170 | -0.342 to -0.041 | 0.125 | 0.375 |
| crossing impaired | raw_slsqp_success_fraction | T4.0_nu | 4 | -0.212 | -0.355 to -0.104 | 0.125 | 0.375 |
| crossing impaired | worker_p95_ms | T3.0_nu | 4 | 26.322 | 7.586 to 40.082 | 0.250 | 0.500 |
| crossing impaired | worker_p95_ms | T3.2_nu | 4 | 25.469 | 6.781 to 38.150 | 0.250 | 0.500 |
| crossing impaired | worker_p95_ms | T4.0_nu | 4 | 30.730 | 20.266 to 40.169 | 0.125 | 0.375 |
| crossing impaired | theta_saturation_terminal_pct | T3.0_nu | 4 | 98.396 | 95.187 to 100.000 | 0.125 | 0.375 |
| crossing impaired | theta_saturation_terminal_pct | T3.2_nu | 4 | 98.396 | 95.187 to 100.000 | 0.125 | 0.375 |
| crossing impaired | theta_saturation_terminal_pct | T4.0_nu | 4 | 98.396 | 95.187 to 100.000 | 0.125 | 0.375 |
| crossing pooled | safe_arrival | T3.0_nu | 10 | -0.100 | -0.300 to 0.000 | 0.317 | 0.952 |
| crossing pooled | safe_arrival | T3.2_nu | 10 | -0.100 | -0.300 to 0.000 | 0.317 | 0.952 |
| crossing pooled | safe_arrival | T4.0_nu | 10 | -0.100 | -0.300 to 0.000 | 0.317 | 0.952 |
| crossing pooled | front_pass | T3.0_nu | 9 | -0.111 | -0.333 to 0.000 | 0.317 | 0.635 |
| crossing pooled | front_pass | T3.2_nu | 9 | 0.000 | -0.333 to 0.333 | 1.000 | 1.000 |
| crossing pooled | front_pass | T4.0_nu | 9 | -0.222 | -0.556 to 0.000 | 0.157 | 0.472 |
| crossing pooled | min_circle_gap_m | T3.0_nu | 10 | -0.078 | -0.224 to 0.053 | 0.695 | 1.000 |
| crossing pooled | min_circle_gap_m | T3.2_nu | 10 | -0.066 | -0.243 to 0.100 | 0.625 | 1.000 |
| crossing pooled | min_circle_gap_m | T4.0_nu | 10 | -0.020 | -0.298 to 0.226 | 0.922 | 1.000 |
| crossing pooled | time_penalized_s | T3.0_nu | 10 | 7.464 | -5.231 to 23.412 | 0.432 | 0.432 |
| crossing pooled | time_penalized_s | T3.2_nu | 10 | 11.105 | -0.851 to 26.562 | 0.160 | 0.320 |
| crossing pooled | time_penalized_s | T4.0_nu | 10 | 11.323 | -0.965 to 26.874 | 0.105 | 0.316 |
| crossing pooled | mean_slack_per_step | T3.0_nu | 10 | 410.545 | -7.986 to 1079.075 | 0.275 | 0.275 |
| crossing pooled | mean_slack_per_step | T3.2_nu | 10 | 683.464 | -22.444 to 1785.541 | 0.131 | 0.262 |
| crossing pooled | mean_slack_per_step | T4.0_nu | 10 | 999.160 | 125.414 to 2082.099 | 0.084 | 0.252 |
| crossing pooled | raw_slsqp_success_fraction | T3.0_nu | 10 | -0.087 | -0.151 to -0.024 | 0.028 | 0.041 |
| crossing pooled | raw_slsqp_success_fraction | T3.2_nu | 10 | -0.111 | -0.195 to -0.042 | 0.014 | 0.041 |
| crossing pooled | raw_slsqp_success_fraction | T4.0_nu | 10 | -0.141 | -0.224 to -0.065 | 0.014 | 0.041 |
| crossing pooled | worker_p95_ms | T3.0_nu | 10 | 20.002 | 8.359 to 30.821 | 0.020 | 0.039 |
| crossing pooled | worker_p95_ms | T3.2_nu | 10 | 20.748 | 9.773 to 30.872 | 0.020 | 0.039 |
| crossing pooled | worker_p95_ms | T4.0_nu | 10 | 22.731 | 11.671 to 32.406 | 0.006 | 0.018 |
| crossing pooled | theta_saturation_terminal_pct | T3.0_nu | 10 | 98.946 | 97.433 to 100.000 | 0.002 | 0.006 |
| crossing pooled | theta_saturation_terminal_pct | T3.2_nu | 10 | 98.946 | 97.479 to 100.000 | 0.002 | 0.006 |
| crossing pooled | theta_saturation_terminal_pct | T4.0_nu | 10 | 98.946 | 97.433 to 100.000 | 0.002 | 0.006 |
| overall | safe_arrival | T3.0_nu | 14 | -0.071 | -0.214 to 0.000 | 0.317 | 0.952 |
| overall | safe_arrival | T3.2_nu | 14 | -0.071 | -0.214 to 0.000 | 0.317 | 0.952 |
| overall | safe_arrival | T4.0_nu | 14 | -0.071 | -0.214 to 0.000 | 0.317 | 0.952 |
| overall | front_pass | T3.0_nu | 11 | -0.091 | -0.273 to 0.000 | 0.317 | 0.952 |
| overall | front_pass | T3.2_nu | 11 | 0.091 | -0.182 to 0.364 | 0.564 | 1.000 |
| overall | front_pass | T4.0_nu | 11 | -0.091 | -0.364 to 0.182 | 0.564 | 1.000 |
| overall | min_circle_gap_m | T3.0_nu | 14 | -0.061 | -0.181 to 0.042 | 0.808 | 1.000 |
| overall | min_circle_gap_m | T3.2_nu | 14 | -0.038 | -0.179 to 0.091 | 0.903 | 1.000 |
| overall | min_circle_gap_m | T4.0_nu | 14 | -0.012 | -0.221 to 0.183 | 1.000 | 1.000 |
| overall | time_penalized_s | T3.0_nu | 14 | 5.593 | -3.287 to 17.236 | 0.217 | 0.518 |
| overall | time_penalized_s | T3.2_nu | 14 | 7.797 | -0.907 to 19.168 | 0.173 | 0.518 |
| overall | time_penalized_s | T4.0_nu | 14 | 8.425 | -0.998 to 20.167 | 0.268 | 0.518 |
| overall | mean_slack_per_step | T3.0_nu | 14 | 293.841 | -7.114 to 795.672 | 0.241 | 0.241 |
| overall | mean_slack_per_step | T3.2_nu | 14 | 713.707 | 118.820 to 1559.546 | 0.020 | 0.061 |
| overall | mean_slack_per_step | T4.0_nu | 14 | 806.201 | 158.988 to 1636.981 | 0.020 | 0.061 |
| overall | raw_slsqp_success_fraction | T3.0_nu | 14 | -0.069 | -0.123 to -0.020 | 0.023 | 0.023 |
| overall | raw_slsqp_success_fraction | T3.2_nu | 14 | -0.096 | -0.162 to -0.040 | 0.007 | 0.020 |
| overall | raw_slsqp_success_fraction | T4.0_nu | 14 | -0.115 | -0.183 to -0.053 | 0.009 | 0.020 |
| overall | worker_p95_ms | T3.0_nu | 14 | 16.809 | 7.530 to 25.769 | 0.011 | 0.013 |
| overall | worker_p95_ms | T3.2_nu | 14 | 17.745 | 9.164 to 26.394 | 0.007 | 0.013 |
| overall | worker_p95_ms | T4.0_nu | 14 | 20.001 | 11.319 to 28.065 | 0.001 | 0.003 |
| overall | theta_saturation_terminal_pct | T3.0_nu | 14 | 98.475 | 97.216 to 99.595 | 0.000 | 0.000 |
| overall | theta_saturation_terminal_pct | T3.2_nu | 14 | 98.475 | 97.223 to 99.595 | 0.000 | 0.000 |
| overall | theta_saturation_terminal_pct | T4.0_nu | 14 | 98.475 | 97.208 to 99.595 | 0.000 | 0.000 |

## Interpretation

The front-passing result is determined from the crossing-plane sign and should be read alongside CPA-side signs and the non-crossing count; see `trial_metrics.csv`. The paired crossing rows above show the observed direction and uncertainty of any change. Small matched samples limit resolution.

The CV profiles show how the propagated posterior variance raises the chance-constraint required center separation. The saturation summaries quantify when the configured adaptive θ reaches its 5.0 ceiling. Slack and solver timing in the tables are observed closed-loop associations and do not by themselves establish a causal mechanism.

The practical operating choice should balance the paired crossing effect, safety, and worker P95/RTF rather than select a horizon from one outcome alone; the measurements above and `fig3` provide that comparison.

## Verification and limitations

Tracked files unchanged: True; validity errors: 0; smoke and mathematical details are in `preflight_passed.json` and `smoke_verification.json`. Ground-truth CPA uses piecewise-linear interpolation and a centered 0.4 s velocity secant; crossing-plane passage is upward only. Yield time and minimum speed are measured from the first control request to passage, or to the execution end if no passage occurs; these measures include initial acceleration from rest. Clearance uses the fixed disc geometry and the user-specified nominal obstacle radius. See per-trial logs for failures and complete matrices.

## Direct answers

**Front passing.** Crossing-plane front counts, among determinate passages, were T2.0_u010: 8/10, T3.0_nu: 6/9, T3.2_nu: 7/9, T4.0_nu: 5/9. The paired front-pass deltas and matched sample sizes are reported above; indeterminate or absent crossings are not silently classified as rear yields.

The paired front-pass comparisons have Holm-adjusted p values T3.0_nu: 0.635 (n=9), T3.2_nu: 1.000 (n=9), T4.0_nu: 0.472 (n=9); none establishes a reduction at the 0.05 level. The observed counts are descriptive and denominators differ when obstacle speed is near zero.

The corresponding CPA-front counts were T2.0_u010: 10/10, T3.0_nu: 7/10, T3.2_nu: 9/10, T4.0_nu: 8/10. A slower obstacle at the crossing is reported as indeterminate rather than forcing a front/rear label.

**Inflation and saturation.** Across all trials the mean per-trial terminal σ medians (m) were T2.0_u010: 0.321, T3.0_nu: 0.515, T3.2_nu: 0.558, T4.0_nu: 0.739; corresponding terminal θ saturation fractions (%) were T2.0_u010: 1.525, T3.0_nu: 100.000, T3.2_nu: 100.000, T4.0_nu: 100.000. The profiles report pooled-entry medians and P90, and the tables report associated slack and solver measurements.

The CV process-noise contribution to position variance grows approximately with lookahead cubed; θ = min(10σ, 5) saturates once σ reaches 0.5 m; the fixed 0.10 s substeps preserve the discrete model at each physical knot. Required separation rises linearly with σ, according to 0.6 + √4.605170186 σ; the measured all-trial terminal required-separation medians averaged T2.0_u010: 1.289 m, T3.0_nu: 1.706 m, T3.2_nu: 1.798 m, T4.0_nu: 2.185 m.

Across pooled crossing trials, mean slack/N was T2.0_u010: 81.385, T3.0_nu: 491.930, T3.2_nu: 764.849, T4.0_nu: 1080.545; mean trial worker P95 (ms) was T2.0_u010: 51.526, T3.0_nu: 71.528, T3.2_nu: 72.273, T4.0_nu: 74.256. These closed-loop differences include changes in behavior and scene exposure, so they do not isolate uncertainty as the sole cause.

For all 14 cells, counts with active RTF ≥ 0.99 and worker P95 < 85 ms respectively were T2.0_u010: 14/14 and 14/14, T3.0_nu: 14/14 and 14/14, T3.2_nu: 14/14 and 14/14, T4.0_nu: 14/14 and 14/14. Individual maxima, solver convergence, retries and safety failures are retained in the trial and summary tables.

**Operating tradeoff.** Under a descriptive rule requiring mean trial worker P95 below 85 ms and mean active RTF at least 0.99, then ranking pooled crossing horizons by safe-arrival rate, classified front-passing rate, and worker P95, the observed choice is T2.0_u010. This ranking is descriptive, not a claim of statistical superiority; the paired intervals and small samples should guide any deployment decision.

The first complete four-variant smoke attempt failed at launch because the isolated scene-tools path was missing. Those smoke receipts are retained under `smoke_attempt_1/`; the path was corrected and a second complete four-variant smoke passed before any matrix trial. No matrix trial was rerun.
