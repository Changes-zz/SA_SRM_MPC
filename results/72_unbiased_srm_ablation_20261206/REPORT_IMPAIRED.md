# Exp 72 Impaired Block

Safe arrivals were adaptive 10/12, theta0 10/12, theta5 8/12, no_srm 11/12. There were 0 timeouts. No pooled continuous metric reached Holm-adjusted p < 0.05.

## Preflight and integrity verification

230 protected mainline SHA-256 entries and 76 Exp 71 source entries passed. The Exp 71 freeze contains 104 source, config and launch entries in total. The frozen Exp 67 inputs also passed. All four smoke tests used bit-identical MC samples. The adaptive schedule increased with the forecast horizon, the static schedules held at 0 and 5, and the zero-weight solver retained the same dynamic chance margins at the test decision.

48/48 attempts have durable receipts, 48/48 pass trace and truth verification, and 0 experiment-owned processes remained at final cleanup. The runner used a 90 s wall limit, RTF target of 1.0 and one OpenBLAS and OMP thread.

All 12 declared cells ran in seed and scenario order, with adaptive, theta0, theta5 and no_srm run consecutively in every cell. The fixed treatment order leaves potential run-position effects. The frozen worker derives its MC seed from the shared config sampling seed plus plan ID. The Exp 67 risk seed field is preserved as manifest metadata.

## Overall and per-scenario results

Values other than Wilson intervals, gap summaries and status counts are trial medians. Circle-gap brackets give Q1 and Q3. Arrival time uses verified physical arrivals. Penalized time assigns 90 s to unsafe, failed or invalid arrivals under the frozen evaluator. Status 8 counts sum final statuses under the Exp 71 floor screen.

| Scope | Variant | Safe / n [Wilson 95% CI] | Circle gap m median [Q1, Q3] / worst | Risk peak | Risk integral | Arrival s | Penalized s | Path m | Worker P95 ms | Accepted % | Status 8 above / breached |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| overall | adaptive | 10/12 [0.552, 0.953] | 0.491 [0.318, 0.545] / -0.076 | 0.665 | 4.350 | 23.520 | 23.520 | 5.941 | 51.014 | 100.000 | 11 / 43 |
| overall | theta0 | 10/12 [0.552, 0.953] | 0.352 [0.137, 0.494] / -0.099 | 0.699 | 8.149 | 31.575 | 31.575 | 6.352 | 52.710 | 100.000 | 15 / 74 |
| overall | theta5 | 8/12 [0.391, 0.862] | 0.419 [-0.026, 0.674] / -0.099 | 0.754 | 7.195 | 26.784 | 32.865 | 5.456 | 59.342 | 100.000 | 11 / 95 |
| overall | no_srm | 11/12 [0.646, 0.985] | 0.430 [0.280, 0.534] / -0.087 | 0.684 | 6.574 | 24.352 | 24.352 | 5.637 | 59.912 | 100.000 | 15 / 12 |
| crossing | adaptive | 4/4 [0.510, 1.000] | 0.538 [0.461, 0.667] / 0.359 | 0.453 | 2.918 | 22.562 | 22.562 | 5.613 | 48.860 | 100.000 | 4 / 0 |
| crossing | theta0 | 3/4 [0.301, 0.954] | 0.339 [0.180, 0.535] / -0.099 | 0.686 | 7.201 | 29.887 | 30.872 | 5.973 | 57.297 | 97.816 | 7 / 40 |
| crossing | theta5 | 4/4 [0.510, 1.000] | 0.685 [0.562, 0.759] / 0.258 | 0.284 | 1.915 | 20.946 | 20.946 | 5.278 | 49.844 | 100.000 | 4 / 0 |
| crossing | no_srm | 4/4 [0.510, 1.000] | 0.540 [0.348, 0.765] / 0.312 | 0.459 | 3.787 | 22.915 | 22.915 | 5.524 | 63.223 | 100.000 | 6 / 0 |
| dual | adaptive | 3/4 [0.301, 0.954] | 0.280 [0.129, 0.454] / -0.071 | 0.742 | 9.098 | 40.188 | 44.794 | 9.444 | 76.681 | 99.736 | 5 / 21 |
| dual | theta0 | 3/4 [0.301, 0.954] | 0.289 [0.104, 0.487] / -0.083 | 0.734 | 9.614 | 42.047 | 42.047 | 9.946 | 65.759 | 99.642 | 5 / 9 |
| dual | theta5 | 2/4 [0.150, 0.850] | 0.113 [-0.083, 0.409] / -0.099 | 0.855 | 13.289 | 44.051 | 66.455 | 9.104 | 75.254 | 91.795 | 5 / 61 |
| dual | no_srm | 4/4 [0.510, 1.000] | 0.298 [0.160, 0.451] / 0.091 | 0.719 | 10.126 | 32.435 | 32.435 | 7.422 | 64.393 | 98.632 | 9 / 0 |
| mixed | adaptive | 3/4 [0.301, 0.954] | 0.504 [0.347, 0.523] / -0.076 | 0.755 | 4.350 | 23.520 | 23.520 | 5.232 | 49.854 | 100.000 | 2 / 22 |
| mixed | theta0 | 4/4 [0.510, 1.000] | 0.391 [0.237, 0.494] / 0.049 | 0.775 | 5.843 | 25.035 | 25.035 | 5.681 | 50.895 | 100.000 | 3 / 25 |
| mixed | theta5 | 2/4 [0.150, 0.850] | 0.262 [-0.028, 0.539] / -0.086 | 0.874 | 7.672 | 26.784 | 56.410 | 5.349 | 55.953 | 91.562 | 2 / 34 |
| mixed | no_srm | 3/4 [0.301, 0.954] | 0.461 [0.313, 0.488] / -0.087 | 0.849 | 6.102 | 24.697 | 24.697 | 5.491 | 53.287 | 100.000 | 0 / 12 |

## Paired comparisons against adaptive

Deltas are comparison minus adaptive. The pooled analysis uses the frozen paired function on the 12 scenario/seed keys. The frozen CLI also runs a separate four-seed analysis in each scenario. Each comparison and scope has its own Holm family across all frozen continuous metrics. Bootstrap intervals use 10,000 resamples of matched deltas. Arrival has only pairs with two finite arrival times. Per-scenario tests have four pairs at most. When ties trigger SciPy’s normal approximation, the frozen evaluator can warn about small samples.

| Variant | Metric | n | Median Δ | Mean Δ | Bootstrap 95% CI for mean Δ | Wilcoxon p | Holm p | W/T/L |
|---|---|---:|---:|---:|---|---:|---:|---:|
| theta0 | min_circle_gap_m | 12 | -0.011 | -0.081 | [-0.207, 0.008] | 0.15137 | 1.00000 | 3/0/9 |
| theta0 | posthoc_risk_peak | 12 | 0.020 | 0.094 | [-0.011, 0.227] | 0.23340 | 1.00000 | 3/0/9 |
| theta0 | posthoc_risk_integral | 12 | 0.041 | 0.658 | [-1.177, 2.786] | 0.67725 | 1.00000 | 5/0/7 |
| theta0 | arrival_s | 12 | -0.554 | 0.204 | [-4.852, 4.980] | 0.46973 | 1.00000 | 9/0/3 |
| theta0 | time_penalized_s | 12 | -0.459 | 0.621 | [-13.670, 15.845] | 0.53369 | 1.00000 | 8/1/3 |
| theta0 | path_length_m | 12 | -0.028 | 0.020 | [-0.621, 0.736] | 0.90967 | 1.00000 | 6/0/6 |
| theta0 | worker_p95_ms | 12 | -0.354 | -0.671 | [-7.200, 6.944] | 0.62207 | 1.00000 | 7/0/5 |
| theta0 | acceptance_fraction | 12 | 0.000 | -0.032 | [-0.099, 0.005] | 0.60018 | 1.00000 | 3/6/3 |
| theta5 | min_circle_gap_m | 12 | -0.002 | -0.053 | [-0.170, 0.042] | 0.85010 | 1.00000 | 6/0/6 |
| theta5 | posthoc_risk_peak | 12 | 0.022 | 0.031 | [-0.049, 0.120] | 0.67725 | 1.00000 | 5/0/7 |
| theta5 | posthoc_risk_integral | 12 | -0.046 | 0.871 | [-1.282, 3.273] | 0.90967 | 1.00000 | 6/0/6 |
| theta5 | arrival_s | 12 | -0.661 | -0.308 | [-4.995, 4.354] | 0.46973 | 1.00000 | 9/0/3 |
| theta5 | time_penalized_s | 12 | -0.175 | 8.911 | [-3.573, 25.101] | 0.87848 | 1.00000 | 7/2/3 |
| theta5 | path_length_m | 12 | -0.028 | -0.279 | [-0.804, 0.232] | 0.33936 | 1.00000 | 7/0/5 |
| theta5 | worker_p95_ms | 12 | -0.435 | 1.669 | [-3.196, 7.743] | 0.85010 | 1.00000 | 6/0/6 |
| theta5 | acceptance_fraction | 12 | 0.000 | -0.040 | [-0.101, 0.002] | 0.24886 | 1.00000 | 2/6/4 |
| no_srm | min_circle_gap_m | 12 | -0.012 | -0.011 | [-0.065, 0.043] | 0.51855 | 1.00000 | 5/0/7 |
| no_srm | posthoc_risk_peak | 12 | 0.006 | 0.037 | [-0.036, 0.119] | 0.73340 | 1.00000 | 6/0/6 |
| no_srm | posthoc_risk_integral | 12 | 0.616 | 0.167 | [-1.278, 1.341] | 0.30127 | 1.00000 | 3/0/9 |
| no_srm | arrival_s | 12 | -1.065 | -2.592 | [-6.583, 0.348] | 0.30127 | 1.00000 | 7/0/5 |
| no_srm | time_penalized_s | 12 | -1.065 | -5.943 | [-14.664, -0.126] | 0.13067 | 1.00000 | 7/1/4 |
| no_srm | path_length_m | 12 | -0.053 | -0.553 | [-1.252, 0.048] | 0.33936 | 1.00000 | 7/0/5 |
| no_srm | worker_p95_ms | 12 | 2.835 | 1.975 | [-3.380, 8.148] | 0.56934 | 1.00000 | 4/0/8 |
| no_srm | acceptance_fraction | 12 | 0.000 | 0.005 | [-0.004, 0.019] | 0.68583 | 1.00000 | 2/7/3 |

| Variant | Improved safety pairs | Regressed safety pairs | Both safe | Both unsafe |
|---|---:|---:|---:|---:|
| theta0 | 1 | 1 | 9 | 1 |
| theta5 | 0 | 2 | 8 | 2 |
| no_srm | 1 | 0 | 10 | 1 |

The paired CSV contains the full pooled and per-scenario metric tests. The statistical summaries retain the frozen family definitions and excluded keys.

## Bifurcation spotlight

Require 3+ safe variants and four valid CPA records. Rank by descending circle-gap spread, then descending peak-risk spread, then scenario and seed. List every variant in selected cells.

| Scenario / seed | Variant | Safe | CPA target | CPA ROS s | CPA since request s | Gap m | Peak risk | Path m |
|---|---|---|---|---:|---:|---:|---:|---:|
| crossing / 1 | adaptive | True | r3_a | 17.901000000 | 14.087000000 | 0.580 | 0.400 | 5.911 |
| crossing / 1 | theta0 | False | r3_a | 20.501000000 | 16.343000000 | -0.099 | 1.000 | 6.630 |
| crossing / 1 | theta5 | True | r3_a | 16.101000000 | 12.460000000 | 0.706 | 0.263 | 5.285 |
| crossing / 1 | no_srm | True | r3_a | 17.901000000 | 14.254000000 | 0.720 | 0.250 | 5.339 |
| mixed / 3 | adaptive | True | r3_a | 11.841000000 | 8.197000000 | 0.488 | 0.562 | 5.265 |
| mixed / 3 | theta0 | True | r3_a | 11.741000000 | 8.110000000 | 0.483 | 0.567 | 5.288 |
| mixed / 3 | theta5 | False | r3_a | 21.801000000 | 18.171000000 | -0.086 | 0.973 | 5.510 |
| mixed / 3 | no_srm | True | r3_a | 11.841000000 | 8.217000000 | 0.446 | 0.609 | 5.217 |
| crossing / 0 | adaptive | True | r3_a | 13.901000000 | 10.256000000 | 0.495 | 0.507 | 5.315 |
| crossing / 0 | theta0 | True | r3_a | 14.001000000 | 10.364000000 | 0.406 | 0.615 | 5.315 |
| crossing / 0 | theta5 | True | r3_a | 14.601000000 | 10.963000000 | 0.664 | 0.306 | 5.271 |
| crossing / 0 | no_srm | True | r3_a | 16.701000000 | 13.056000000 | 0.312 | 0.718 | 5.708 |

CPA is the continuous piecewise-linear minimum used by Exp 67. The spotlight JSON preserves full-precision ROS timestamps for each observed target, including targets other than the closest.

## Unsafe arrivals, timeouts and timing regressions

Timing flags use worker P95 ≥80 ms, maximum ≥100 ms or evaluator RTF <0.99. The raw traces and frozen metric records are retained per trial.

48/48 trials had worker P95 below 80 ms. The highest trial P95 was 79.051 ms and the highest worker maximum was 83.616 ms.

- **mixed_seed00_impaired_adaptive** goal_reached, safe_arrival=False, circle/wall gap -0.076/0.460 m, arrival 38.023 s, terminal goal error 0.021 m, worker P95/max 77.608/80.161 ms, RTF 1.000. Validity errors were none.
- **mixed_seed00_impaired_theta5** goal_reached, safe_arrival=False, circle/wall gap -0.008/0.245 m, arrival 35.195 s, terminal goal error 0.005 m, worker P95/max 63.332/79.924 ms, RTF 1.000. Validity errors were none.
- **mixed_seed00_impaired_no_srm** goal_reached, safe_arrival=False, circle/wall gap -0.087/0.238 m, arrival 41.344 s, terminal goal error 0.014 m, worker P95/max 78.090/81.166 ms, RTF 1.000. Validity errors were none.
- **crossing_seed01_impaired_theta0** goal_reached, safe_arrival=False, circle/wall gap -0.099/0.208 m, arrival 38.892 s, terminal goal error 0.099 m, worker P95/max 78.621/82.744 ms, RTF 1.090. Validity errors were none.
- **dual_seed02_impaired_theta5** goal_reached, safe_arrival=False, circle/wall gap -0.099/1.492 m, arrival 45.192 s, terminal goal error 0.099 m, worker P95/max 79.051/83.616 ms, RTF 1.000. Validity errors were none.
- **dual_seed03_impaired_adaptive** goal_reached, safe_arrival=False, circle/wall gap -0.071/0.243 m, arrival 53.108 s, terminal goal error 0.030 m, worker P95/max 78.654/82.411 ms, RTF 1.000. Validity errors were none.
- **dual_seed03_impaired_theta0** goal_reached, safe_arrival=False, circle/wall gap -0.083/0.260 m, arrival 47.229 s, terminal goal error 0.099 m, worker P95/max 78.074/79.964 ms, RTF 1.000. Validity errors were none.
- **dual_seed03_impaired_theta5** goal_reached, safe_arrival=False, circle/wall gap -0.078/0.248 m, arrival 49.371 s, terminal goal error 0.100 m, worker P95/max 77.552/79.832 ms, RTF 1.000. Validity errors were none.
- **mixed_seed03_impaired_theta5** goal_reached, safe_arrival=False, circle/wall gap -0.086/1.296 m, arrival 30.748 s, terminal goal error 0.004 m, worker P95/max 78.368/79.983 ms, RTF 1.000. Validity errors were none.

The frozen RTF field spans the full watchdog trace. Restricting the same calculation to ticks at or after the first solver request changed RTF by at least 0.01 for dual_seed00_impaired_adaptive (1.150 → 0.99953), dual_seed00_impaired_theta0 (1.153 → 0.99957), crossing_seed01_impaired_adaptive (1.135 → 0.99957), crossing_seed01_impaired_theta0 (1.090 → 0.99954), mixed_seed01_impaired_theta5 (1.155 → 0.99961), mixed_seed01_impaired_no_srm (1.143 → 0.99947), crossing_seed02_impaired_no_srm (1.166 → 0.99953), dual_seed02_impaired_theta0 (1.076 → 0.99962), crossing_seed03_impaired_theta5 (1.079 → 0.99957), crossing_seed03_impaired_no_srm (1.085 → 0.99954), dual_seed03_impaired_no_srm (1.071 → 0.99955).
