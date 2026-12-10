# Dual homotopy and reduced θ saturation

All 84 matched trials are retained. New receipts: 28/28; trials with validity errors: 0.

| Group | Variant | Safe / n | Front / classified | Gap (m) | Penalized time (s) | Slack/N | SLSQP success | Worker P95 (ms) | Terminal θ saturation (%) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| overall | T2.0_u010 | 14/14 | 8/12 | 0.551 | 28.086 | 66.566 | 0.966 | 54.358 | 1.525 |
| overall | T2.0_dual_homotopy | 12/14 | 7/11 | 0.369 | 40.273 | 209.419 | 0.871 | 74.922 | 2.625 |
| overall | T3.0_nu | 13/14 | 6/11 | 0.490 | 33.680 | 360.408 | 0.897 | 71.166 | 100.000 |
| overall | T3.0_nu_sref075 | 12/14 | 7/11 | 0.569 | 35.541 | 488.922 | 0.911 | 69.885 | 1.892 |
| overall | T3.2_nu | 13/14 | 8/11 | 0.513 | 35.883 | 780.274 | 0.870 | 72.102 | 100.000 |
| overall | T4.0_nu | 13/14 | 6/11 | 0.539 | 36.512 | 872.768 | 0.850 | 74.358 | 100.000 |
| crossing pooled | T2.0_u010 | 10/10 | 8/10 | 0.586 | 26.859 | 81.385 | 0.974 | 51.526 | 1.054 |
| crossing pooled | T2.0_dual_homotopy | 8/10 | 7/9 | 0.314 | 43.532 | 242.852 | 0.834 | 74.770 | 2.589 |
| crossing pooled | T3.0_nu | 9/10 | 6/9 | 0.509 | 34.322 | 491.930 | 0.887 | 71.528 | 100.000 |
| crossing pooled | T3.0_nu_sref075 | 9/10 | 7/9 | 0.587 | 31.974 | 617.283 | 0.912 | 69.673 | 2.048 |
| crossing pooled | T3.2_nu | 9/10 | 7/9 | 0.520 | 37.964 | 764.849 | 0.863 | 72.273 | 100.000 |
| crossing pooled | T4.0_nu | 9/10 | 5/9 | 0.567 | 38.181 | 1080.545 | 0.833 | 74.256 | 100.000 |

Paired deltas use treatment minus baseline with 10,000 bootstrap resamples and two-sided Wilcoxon tests; missing/indeterminate front sides are excluded only from that metric. Arrival time includes arrivals only; penalized time assigns 90 s for unsuccessful or unsafe trials. Small samples limit inference.

| Group | Comparison | Metric | n | Mean delta | Bootstrap 95% CI | Wilcoxon p |
|---|---|---|---:|---:|---|---:|
| overall | T2.0_dual_homotopy − T2.0_u010 | safe_arrival | 14 | -0.143 | -0.357 to 0.000 | 0.157 |
| overall | T2.0_dual_homotopy − T2.0_u010 | front_pass | 11 | 0.000 | 0.000 to 0.000 | 1.000 |
| overall | T2.0_dual_homotopy − T2.0_u010 | min_circle_gap_m | 14 | -0.182 | -0.350 to -0.036 | 0.025 |
| overall | T2.0_dual_homotopy − T2.0_u010 | time_penalized_s | 14 | 12.186 | 1.850 to 25.693 | 0.013 |
| overall | T2.0_dual_homotopy − T2.0_u010 | mean_slack_per_step | 14 | 142.852 | -88.813 to 410.348 | 0.064 |
| overall | T2.0_dual_homotopy − T2.0_u010 | raw_slsqp_success_fraction | 14 | -0.094 | -0.223 to -0.007 | 0.075 |
| overall | T2.0_dual_homotopy − T2.0_u010 | worker_p95_ms | 14 | 20.564 | 13.283 to 27.512 | 0.00024 |
| overall | T2.0_dual_homotopy − T2.0_u010 | theta_saturation_terminal_pct | 14 | 1.100 | -0.576 to 3.173 | 0.314 |
| overall | T3.0_nu_sref075 − T3.0_nu | safe_arrival | 14 | -0.071 | -0.286 to 0.143 | 0.564 |
| overall | T3.0_nu_sref075 − T3.0_nu | front_pass | 11 | 0.091 | 0.000 to 0.273 | 0.317 |
| overall | T3.0_nu_sref075 − T3.0_nu | min_circle_gap_m | 14 | 0.079 | -0.094 to 0.234 | 0.542 |
| overall | T3.0_nu_sref075 − T3.0_nu | time_penalized_s | 14 | 1.862 | -13.480 to 16.675 | 0.855 |
| overall | T3.0_nu_sref075 − T3.0_nu | mean_slack_per_step | 14 | 128.514 | -673.927 to 1106.217 | 0.626 |
| overall | T3.0_nu_sref075 − T3.0_nu | raw_slsqp_success_fraction | 14 | 0.015 | -0.040 to 0.065 | 0.650 |
| overall | T3.0_nu_sref075 − T3.0_nu | worker_p95_ms | 14 | -1.282 | -5.215 to 2.210 | 0.715 |
| overall | T3.0_nu_sref075 − T3.0_nu | theta_saturation_terminal_pct | 14 | -98.108 | -99.565 to -96.088 | 0.00012 |
| overall | T3.0_nu_sref075 − T2.0_u010 | safe_arrival | 14 | -0.143 | -0.357 to 0.000 | 0.157 |
| overall | T3.0_nu_sref075 − T2.0_u010 | front_pass | 11 | 0.000 | 0.000 to 0.000 | 1.000 |
| overall | T3.0_nu_sref075 − T2.0_u010 | min_circle_gap_m | 14 | 0.018 | -0.134 to 0.127 | 0.153 |
| overall | T3.0_nu_sref075 − T2.0_u010 | time_penalized_s | 14 | 7.455 | -2.105 to 20.093 | 0.135 |
| overall | T3.0_nu_sref075 − T2.0_u010 | mean_slack_per_step | 14 | 422.355 | -106.910 to 1331.048 | 0.058 |
| overall | T3.0_nu_sref075 − T2.0_u010 | raw_slsqp_success_fraction | 14 | -0.054 | -0.101 to -0.015 | 0.007 |
| overall | T3.0_nu_sref075 − T2.0_u010 | worker_p95_ms | 14 | 15.527 | 7.924 to 22.871 | 0.003 |
| overall | T3.0_nu_sref075 − T2.0_u010 | theta_saturation_terminal_pct | 14 | 0.368 | -1.046 to 1.880 | 0.672 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | safe_arrival | 10 | -0.200 | -0.500 to 0.000 | 0.157 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | front_pass | 9 | 0.000 | 0.000 to 0.000 | 1.000 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | min_circle_gap_m | 10 | -0.272 | -0.474 to -0.100 | 0.014 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | time_penalized_s | 10 | 16.673 | 2.482 to 34.740 | 0.020 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | mean_slack_per_step | 10 | 161.466 | -145.459 to 516.522 | 0.214 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | raw_slsqp_success_fraction | 10 | -0.140 | -0.310 to -0.029 | 0.038 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | worker_p95_ms | 10 | 23.244 | 14.309 to 31.314 | 0.004 |
| crossing pooled | T2.0_dual_homotopy − T2.0_u010 | theta_saturation_terminal_pct | 10 | 1.535 | -0.668 to 4.348 | 0.345 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | safe_arrival | 10 | 0.000 | -0.300 to 0.300 | 1.000 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | front_pass | 9 | 0.111 | 0.000 to 0.333 | 0.317 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | min_circle_gap_m | 10 | 0.078 | -0.151 to 0.280 | 0.770 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | time_penalized_s | 10 | -2.348 | -21.613 to 16.343 | 0.625 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | mean_slack_per_step | 10 | 125.353 | -1007.604 to 1504.569 | 0.922 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | raw_slsqp_success_fraction | 10 | 0.025 | -0.040 to 0.087 | 0.846 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | worker_p95_ms | 10 | -1.855 | -6.433 to 1.571 | 0.492 |
| crossing pooled | T3.0_nu_sref075 − T3.0_nu | theta_saturation_terminal_pct | 10 | -97.952 | -100.000 to -95.214 | 0.002 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | safe_arrival | 10 | -0.100 | -0.300 to 0.000 | 0.317 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | front_pass | 9 | 0.000 | 0.000 to 0.000 | 1.000 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | min_circle_gap_m | 10 | 0.000 | -0.203 to 0.143 | 0.275 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | time_penalized_s | 10 | 5.116 | -5.312 to 20.262 | 0.557 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | mean_slack_per_step | 10 | 535.898 | -209.092 to 1803.784 | 0.275 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | raw_slsqp_success_fraction | 10 | -0.062 | -0.127 to -0.010 | 0.027 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | worker_p95_ms | 10 | 18.147 | 7.604 to 27.598 | 0.014 |
| crossing pooled | T3.0_nu_sref075 − T2.0_u010 | theta_saturation_terminal_pct | 10 | 0.994 | -0.655 to 2.813 | 0.357 |

## Direct findings

**Dual homotopy:** crossing front passage was 7/9 versus 8/10 at baseline; all 9 classifiable matched pairs had the same front/rear result (mean paired difference 0.000). The different denominators reflect an indeterminate passage. Crossing safe arrival fell from 10/10 to 8/10, while paired mean minimum gap changed by -0.272 m (bootstrap 95% CI -0.474 to -0.100). Overall mean worker P95 rose from 54.358 to 74.922 ms. The observed runs do not support the hoped-for reduction in front passing without clearance and latency penalties.
Across the dual-homotopy trials, trial-mean trigger, secondary-run, and rear-seed-win rates were 67.935%, 47.358%, and 14.167% of result frames respectively.
**σ_ref = 0.75 at 3 s:** mean terminal θ saturation dropped from 100.000% to 1.892% (paired change -98.108 percentage points), but safe arrival was 12/14 versus 13/14. The paired intervals for gap, penalized time, and slack include zero, so these trials do not establish an improvement in those outcomes. Compared with the 2 s baseline, this 3 s variant still had higher mean slack cost/N (488.922 versus 66.566) and worker P95 (69.885 versus 54.358 ms); these associations do not isolate CV inflation as their sole cause.
One new trial timed out; four new trials were unsafe, including the timeout. All remain in the dataset. The reported p values are unadjusted for multiple comparisons.

The 3 s σ-ref comparison holds the horizon and CV substeps fixed; any measured differences are closed-loop outcomes, not proof of a single causal mechanism. The dual-seed telemetry and individual crossing sides are retained in the trial CSV. Dotted paths in figure 2 represent obstacle truth; dashed robot paths denote unsafe arrivals.

Stage A replay used reconstructed prior controls but could not reconstruct previous slack. See stage_a_offline_gate.json and verification.json for the numerical reproducibility observations and remaining validity details.
