# Exp 72 Nominal Block

Safe arrivals were adaptive 11/12, theta0 11/12, theta5 10/12, no_srm 11/12. There were 0 timeouts. No pooled continuous metric reached Holm-adjusted p < 0.05.

## Preflight and integrity verification

230 protected mainline SHA-256 entries and 76 Exp 71 source entries passed. The Exp 71 freeze contains 104 source, config and launch entries in total. The frozen Exp 67 inputs also passed. All four smoke tests used bit-identical MC samples. The adaptive schedule increased with the forecast horizon, the static schedules held at 0 and 5, and the zero-weight solver retained the same dynamic chance margins at the test decision.

48/48 attempts have durable receipts, 48/48 pass trace and truth verification, and 0 experiment-owned processes remained at final cleanup. The runner used a 90 s wall limit, RTF target of 1.0 and one OpenBLAS and OMP thread.

All 12 declared cells ran in seed and scenario order, with adaptive, theta0, theta5 and no_srm run consecutively in every cell. The fixed treatment order leaves potential run-position effects. The frozen worker derives its MC seed from the shared config sampling seed plus plan ID. The Exp 67 risk seed field is preserved as manifest metadata.

## Overall and per-scenario results

Values other than Wilson intervals, gap summaries and status counts are trial medians. Circle-gap brackets give Q1 and Q3. Arrival time uses verified physical arrivals. Penalized time assigns 90 s to unsafe, failed or invalid arrivals under the frozen evaluator. Status 8 counts sum final statuses under the Exp 71 floor screen.

| Scope | Variant | Safe / n [Wilson 95% CI] | Circle gap m median [Q1, Q3] / worst | Risk peak | Risk integral | Arrival s | Penalized s | Path m | Worker P95 ms | Accepted % | Status 8 above / breached |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| overall | adaptive | 11/12 [0.646, 0.985] | 0.466 [0.208, 0.588] / -0.082 | 0.758 | 4.228 | 23.437 | 23.437 | 5.490 | 52.529 | 100.000 | 13 / 39 |
| overall | theta0 | 11/12 [0.646, 0.985] | 0.475 [0.228, 0.693] / -0.105 | 0.676 | 4.447 | 21.652 | 21.652 | 5.264 | 50.341 | 100.000 | 1 / 67 |
| overall | theta5 | 10/12 [0.552, 0.953] | 0.486 [0.245, 0.610] / -0.103 | 0.641 | 4.290 | 22.823 | 22.823 | 5.367 | 49.012 | 100.000 | 12 / 86 |
| overall | no_srm | 11/12 [0.646, 0.985] | 0.435 [0.231, 0.542] / -0.053 | 0.700 | 5.950 | 24.285 | 24.285 | 5.843 | 56.412 | 100.000 | 19 / 28 |
| crossing | adaptive | 4/4 [0.510, 1.000] | 0.658 [0.474, 0.805] / 0.224 | 0.322 | 1.859 | 20.057 | 20.057 | 5.155 | 39.485 | 100.000 | 1 / 0 |
| crossing | theta0 | 4/4 [0.510, 1.000] | 0.698 [0.611, 0.787] / 0.373 | 0.271 | 1.806 | 19.728 | 19.728 | 5.147 | 36.958 | 100.000 | 0 / 0 |
| crossing | theta5 | 4/4 [0.510, 1.000] | 0.648 [0.473, 0.785] / 0.177 | 0.328 | 1.937 | 20.801 | 20.801 | 5.257 | 44.835 | 100.000 | 5 / 0 |
| crossing | no_srm | 4/4 [0.510, 1.000] | 0.561 [0.388, 0.745] / 0.268 | 0.432 | 2.906 | 20.812 | 20.812 | 5.479 | 43.485 | 100.000 | 3 / 0 |
| dual | adaptive | 3/4 [0.301, 0.954] | 0.206 [0.132, 0.327] / -0.082 | 0.815 | 12.172 | 40.549 | 40.549 | 9.212 | 64.289 | 99.773 | 8 / 25 |
| dual | theta0 | 3/4 [0.301, 0.954] | 0.197 [0.075, 0.370] / -0.105 | 0.816 | 16.895 | 39.578 | 51.368 | 8.677 | 59.533 | 99.934 | 1 / 67 |
| dual | theta5 | 3/4 [0.301, 0.954] | 0.388 [0.175, 0.569] / -0.103 | 0.626 | 13.377 | 54.753 | 54.753 | 11.266 | 76.401 | 99.373 | 6 / 57 |
| dual | no_srm | 3/4 [0.301, 0.954] | 0.272 [0.076, 0.471] / -0.053 | 0.764 | 13.939 | 36.080 | 36.080 | 8.689 | 65.875 | 98.800 | 10 / 25 |
| mixed | adaptive | 4/4 [0.510, 1.000] | 0.466 [0.355, 0.486] / 0.052 | 0.768 | 4.228 | 23.437 | 23.437 | 5.405 | 51.420 | 100.000 | 4 / 14 |
| mixed | theta0 | 4/4 [0.510, 1.000] | 0.475 [0.357, 0.505] / 0.076 | 0.756 | 4.447 | 21.652 | 21.652 | 5.174 | 47.362 | 100.000 | 0 / 0 |
| mixed | theta5 | 3/4 [0.301, 0.954] | 0.466 [0.342, 0.478] / -0.018 | 0.761 | 4.290 | 22.823 | 22.823 | 5.195 | 48.151 | 100.000 | 1 / 29 |
| mixed | no_srm | 4/4 [0.510, 1.000] | 0.478 [0.350, 0.515] / 0.077 | 0.766 | 5.950 | 24.285 | 24.285 | 5.558 | 53.405 | 100.000 | 6 / 3 |

## Paired comparisons against adaptive

Deltas are comparison minus adaptive. The pooled analysis uses the frozen paired function on the 12 scenario/seed keys. The frozen CLI also runs a separate four-seed analysis in each scenario. Each comparison and scope has its own Holm family across all frozen continuous metrics. Bootstrap intervals use 10,000 resamples of matched deltas. Arrival has only pairs with two finite arrival times. Per-scenario tests have four pairs at most. When ties trigger SciPy’s normal approximation, the frozen evaluator can warn about small samples.

| Variant | Metric | n | Median Δ | Mean Δ | Bootstrap 95% CI for mean Δ | Wilcoxon p | Holm p | W/T/L |
|---|---|---:|---:|---:|---|---:|---:|---:|
| theta0 | min_circle_gap_m | 12 | 0.022 | 0.029 | [-0.007, 0.066] | 0.20361 | 1.00000 | 8/0/4 |
| theta0 | posthoc_risk_peak | 12 | -0.012 | -0.015 | [-0.062, 0.036] | 0.46973 | 1.00000 | 8/0/4 |
| theta0 | posthoc_risk_integral | 12 | 0.139 | 1.732 | [-0.755, 4.921] | 0.62207 | 1.00000 | 5/0/7 |
| theta0 | arrival_s | 12 | -0.059 | 2.188 | [-3.652, 10.119] | 0.85010 | 1.00000 | 6/0/6 |
| theta0 | time_penalized_s | 12 | -0.123 | 1.806 | [-4.063, 9.749] | 0.85886 | 1.00000 | 6/1/5 |
| theta0 | path_length_m | 12 | 0.004 | 0.665 | [-0.691, 2.577] | 0.85010 | 1.00000 | 6/0/6 |
| theta0 | worker_p95_ms | 12 | -3.096 | -4.250 | [-8.013, -0.660] | 0.15137 | 1.00000 | 7/0/5 |
| theta0 | acceptance_fraction | 12 | 0.000 | -0.004 | [-0.070, 0.051] | 0.68583 | 1.00000 | 3/7/2 |
| theta5 | min_circle_gap_m | 12 | 0.000 | 0.024 | [-0.019, 0.081] | 0.79102 | 1.00000 | 6/0/6 |
| theta5 | posthoc_risk_peak | 12 | -0.013 | -0.037 | [-0.097, 0.004] | 0.23340 | 1.00000 | 8/0/4 |
| theta5 | posthoc_risk_integral | 12 | 0.062 | 1.719 | [-0.819, 5.099] | 0.42383 | 1.00000 | 5/0/7 |
| theta5 | arrival_s | 12 | 0.520 | 5.454 | [0.082, 12.806] | 0.02686 | 0.56396 | 2/0/10 |
| theta5 | time_penalized_s | 12 | 0.457 | 6.953 | [0.047, 17.719] | 0.04086 | 0.81720 | 2/1/9 |
| theta5 | path_length_m | 12 | 0.054 | 0.867 | [-0.101, 2.215] | 0.12939 | 1.00000 | 2/0/10 |
| theta5 | worker_p95_ms | 12 | 1.406 | 2.572 | [-1.159, 7.302] | 0.20361 | 1.00000 | 3/0/9 |
| theta5 | acceptance_fraction | 12 | 0.000 | -0.008 | [-0.019, -0.001] | 0.07962 | 1.00000 | 1/7/4 |
| no_srm | min_circle_gap_m | 12 | -0.005 | -0.004 | [-0.049, 0.047] | 0.62207 | 1.00000 | 6/0/6 |
| no_srm | posthoc_risk_peak | 12 | 0.007 | 0.006 | [-0.047, 0.057] | 0.85010 | 1.00000 | 6/0/6 |
| no_srm | posthoc_risk_integral | 12 | 0.820 | 0.813 | [-0.298, 1.961] | 0.15137 | 1.00000 | 2/0/10 |
| no_srm | arrival_s | 12 | -0.285 | -0.402 | [-2.260, 1.478] | 0.62207 | 1.00000 | 8/0/4 |
| no_srm | time_penalized_s | 12 | -0.226 | -0.021 | [-1.747, 1.695] | 0.78968 | 1.00000 | 7/1/4 |
| no_srm | path_length_m | 12 | -0.017 | -0.246 | [-0.811, 0.170] | 0.33936 | 1.00000 | 8/0/4 |
| no_srm | worker_p95_ms | 12 | 0.893 | 0.398 | [-5.456, 6.638] | 1.00000 | 1.00000 | 6/0/6 |
| no_srm | acceptance_fraction | 12 | 0.000 | -0.001 | [-0.005, 0.003] | 1.00000 | 1.00000 | 2/8/2 |

| Variant | Improved safety pairs | Regressed safety pairs | Both safe | Both unsafe |
|---|---:|---:|---:|---:|
| theta0 | 0 | 0 | 11 | 1 |
| theta5 | 0 | 1 | 10 | 1 |
| no_srm | 0 | 0 | 11 | 1 |

The paired CSV contains the full pooled and per-scenario metric tests. The statistical summaries retain the frozen family definitions and excluded keys.

## Bifurcation spotlight

Require 3+ safe variants and four valid CPA records. Rank by descending circle-gap spread, then descending peak-risk spread, then scenario and seed. List every variant in selected cells.

| Scenario / seed | Variant | Safe | CPA target | CPA ROS s | CPA since request s | Gap m | Peak risk | Path m |
|---|---|---|---|---:|---:|---:|---:|---:|
| dual / 1 | adaptive | True | r3_a | 26.601000000 | 22.996000000 | 0.210 | 0.812 | 8.832 |
| dual / 1 | theta0 | True | r3_b | 47.801000000 | 43.680000000 | 0.135 | 0.862 | 18.564 |
| dual / 1 | theta5 | True | r3_a | 20.761000000 | 17.153000000 | 0.508 | 0.490 | 9.108 |
| dual / 1 | no_srm | True | r3_b | 31.941000000 | 28.315000000 | 0.424 | 0.651 | 8.701 |
| crossing / 0 | adaptive | True | r3_a | 13.501000000 | 9.887000000 | 0.558 | 0.428 | 5.162 |
| crossing / 0 | theta0 | True | r3_a | 14.501000000 | 10.906000000 | 0.690 | 0.279 | 5.108 |
| crossing / 0 | theta5 | True | r3_a | 13.701000000 | 10.085000000 | 0.572 | 0.411 | 5.169 |
| crossing / 0 | no_srm | True | r3_a | 13.601000000 | 9.979000000 | 0.429 | 0.588 | 5.164 |
| crossing / 3 | adaptive | True | r3_a | 28.081000000 | 24.479000000 | 0.224 | 0.798 | 9.049 |
| crossing / 3 | theta0 | True | r3_a | 28.181000000 | 24.021000000 | 0.373 | 0.651 | 9.101 |
| crossing / 3 | theta5 | True | r3_a | 23.801000000 | 20.180000000 | 0.177 | 0.834 | 8.384 |
| crossing / 3 | no_srm | True | r3_a | 22.661000000 | 19.049000000 | 0.268 | 0.761 | 9.041 |

CPA is the continuous piecewise-linear minimum used by Exp 67. The spotlight JSON preserves full-precision ROS timestamps for each observed target, including targets other than the closest.

## Unsafe arrivals, timeouts and timing regressions

Timing flags use worker P95 ≥80 ms, maximum ≥100 ms or evaluator RTF <0.99. The raw traces and frozen metric records are retained per trial.

48/48 trials had worker P95 below 80 ms. The highest trial P95 was 78.897 ms and the highest worker maximum was 87.005 ms.

- **mixed_seed00_nominal_theta5** goal_reached, safe_arrival=False, circle/wall gap -0.018/0.251 m, arrival 35.584 s, terminal goal error 0.011 m, worker P95/max 70.684/78.756 ms, RTF 1.000. Validity errors were none.
- **dual_seed03_nominal_adaptive** goal_reached, safe_arrival=False, circle/wall gap -0.082/0.253 m, arrival 47.891 s, terminal goal error 0.099 m, worker P95/max 77.797/79.654 ms, RTF 1.000. Validity errors were none.
- **dual_seed03_nominal_theta0** goal_reached, safe_arrival=False, circle/wall gap -0.105/0.281 m, arrival 52.477 s, terminal goal error 0.015 m, worker P95/max 78.897/83.713 ms, RTF 1.067. Validity errors were none.
- **dual_seed03_nominal_theta5** goal_reached, safe_arrival=False, circle/wall gap -0.103/0.268 m, arrival 84.315 s, terminal goal error 0.099 m, worker P95/max 78.430/87.005 ms, RTF 1.000. Validity errors were none.
- **dual_seed03_nominal_no_srm** goal_reached, safe_arrival=False, circle/wall gap -0.053/0.270 m, arrival 43.321 s, terminal goal error 0.015 m, worker P95/max 74.134/79.788 ms, RTF 1.000. Validity errors were none.

The frozen RTF field spans the full watchdog trace. Restricting the same calculation to ticks at or after the first solver request changed RTF by at least 0.01 for mixed_seed00_nominal_adaptive (1.110 → 0.99944), crossing_seed01_nominal_no_srm (1.157 → 0.99960), mixed_seed01_nominal_adaptive (1.159 → 0.99968), dual_seed02_nominal_theta5 (1.052 → 0.99960), mixed_seed02_nominal_no_srm (1.173 → 0.99954), crossing_seed03_nominal_theta0 (1.097 → 0.99961), dual_seed03_nominal_theta0 (1.067 → 0.99956).
