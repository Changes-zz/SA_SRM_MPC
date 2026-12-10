# Exp 72 | Matched SA-SRM ablation

The frozen design retained 96 Gazebo trials across 24 matched cells. 82/96 trials satisfied the frozen safe-arrival rule. Nominal safe arrivals were adaptive 11/12, theta0 11/12, theta5 10/12, no_srm 11/12. Impaired safe arrivals were adaptive 10/12, theta0 10/12, theta5 8/12, no_srm 11/12. Combined safe arrivals were adaptive 21/24, theta0 21/24, theta5 18/24, no_srm 22/24.

## Design and integrity

Each block crossed four predeclared seeds with crossing, dual and mixed scenes. All four variants shared the Exp 71 engineering configuration, scene seed and matched inputs within each cell. Adaptive continuously maps forecast uncertainty to theta, Theta 0 uses uniform spectral weights, Theta 5 uses fixed upper-tail weighting, and No SRM sets the risk objective coefficient to zero while retaining chance constraints. The impaired condition combines Gaussian measurement noise with standard deviation 0.01 m and a 0.05 s simulation-time delay. The comparison estimates their joint effect in this design.

The post-run gate checked 230 protected mainline hashes and 76 Exp 71 source hashes within 104 total Exp 71 freeze entries. Frozen Exp 67 inputs passed as well. The receipts contained 48/48 nominal and 48/48 impaired attempts in manifest order, with 96/96 valid traces, truth and post-hoc output records. Cleanup recorded 0 nominal and 0 impaired residual experiment-owned Gazebo/ROS processes. The final process check found 0.

Runs were serial in the predeclared variant order, leaving possible run-position effects. Every receipt is retained. The worker derives its Monte Carlo seed from the shared sampling seed plus the runtime plan ID. The preflight smoke matched the draws at a fixed decision. The closed-loop trajectories can produce different request sequences. The Exp 67 risk seed field is preserved as manifest metadata.

[Preflight audit](preflight_passed.json) · [Nominal receipts](trial_execution_nominal.jsonl) · [Impaired receipts](trial_execution_impaired.jsonl) · [Nominal cleanup](cleanup_nominal.json) · [Impaired cleanup](cleanup_impaired.json) · [All canonical rows](canonical_rows_all.json)

## Statistics

The summary tables show trial medians except for Wilson 95% safety intervals, cylinder-gap quartiles and minimum, and summed status counts. Safe arrival requires a goal event, a terminal error of at most 0.10 m, complete support and continuous cylinder and wall clearances of at least 0.02 m. Verified arrival includes physical arrivals that breached clearance. Penalized time assigns unsafe or unsuccessful trials the fixed 90 s penalty. Realized risk uses the frozen truth-based loss integrated over the observed execution window. Its integral can grow with exposure time.

Paired deltas are comparison minus adaptive. The frozen Exp 67 analysis uses the two-sided Wilcoxon test and 10,000 bootstrap resamples of matched deltas for the mean CI. Each comparison and scope has its own Holm family across the frozen continuous metrics. The bootstrap intervals are pointwise. W/T/L counts follow the metric direction for the comparison variant. Arrival-time tests use pairs with two verified physical arrivals. Safety transitions are matched counts, with marginal Wilson intervals shown in the summary. The detail CSVs include the full continuous metric families and scenario-level tests. The small per-scenario samples can trigger the frozen SciPy Wilcoxon normal-approximation warning when deltas include zeros.

### Nominal | 48 trials, 12 matched cells

Safe arrivals were adaptive 11/12, theta0 11/12, theta5 10/12, no_srm 11/12. No pooled continuous comparison met Holm-adjusted p < 0.05.

Theta 5 minus adaptive had a matched median arrival delta of 0.520 s across 12 verified arrival pairs and a matched median cylinder-gap delta of 0.000 m. The Holm-adjusted p-values were 0.56396 and 1, respectively. No SRM minus adaptive had a matched median integrated-risk delta of 0.820 loss s with Holm-adjusted p = 1.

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

| Variant | Outcome | n | Median Δ | Mean Δ | Mean Δ bootstrap 95% CI | Wilcoxon p | Holm p | W/T/L |
|---|---|---:|---:|---:|---|---:|---:|---:|
| theta0 | Cylinder gap (m) | 12 | 0.022 | 0.029 | [-0.007, 0.066] | 0.20361 | 1 | 8/0/4 |
| theta0 | Wall gap (m) | 12 | 0.000 | -0.060 | [-0.210, 0.035] | 0.90967 | 1 | 7/0/5 |
| theta0 | Peak realized risk | 12 | -0.012 | -0.015 | [-0.062, 0.036] | 0.46973 | 1 | 8/0/4 |
| theta0 | Integrated realized risk | 12 | 0.139 | 1.732 | [-0.755, 4.921] | 0.62207 | 1 | 5/0/7 |
| theta0 | Verified arrival (s) | 12 | -0.059 | 2.188 | [-3.652, 10.119] | 0.8501 | 1 | 6/0/6 |
| theta0 | Penalized arrival (s) | 12 | -0.123 | 1.806 | [-4.063, 9.749] | 0.85886 | 1 | 6/1/5 |
| theta0 | Path length (m) | 12 | 0.004 | 0.665 | [-0.691, 2.577] | 0.8501 | 1 | 6/0/6 |
| theta0 | Worker P95 (ms) | 12 | -3.096 | -4.250 | [-8.013, -0.660] | 0.15137 | 1 | 7/0/5 |
| theta5 | Cylinder gap (m) | 12 | 0.000 | 0.024 | [-0.019, 0.081] | 0.79102 | 1 | 6/0/6 |
| theta5 | Wall gap (m) | 12 | -0.050 | -0.218 | [-0.461, -0.029] | 0.063965 | 1 | 5/0/7 |
| theta5 | Peak realized risk | 12 | -0.013 | -0.037 | [-0.097, 0.004] | 0.2334 | 1 | 8/0/4 |
| theta5 | Integrated realized risk | 12 | 0.062 | 1.719 | [-0.819, 5.099] | 0.42383 | 1 | 5/0/7 |
| theta5 | Verified arrival (s) | 12 | 0.520 | 5.454 | [0.082, 12.806] | 0.026855 | 0.56396 | 2/0/10 |
| theta5 | Penalized arrival (s) | 12 | 0.457 | 6.953 | [0.047, 17.719] | 0.04086 | 0.8172 | 2/1/9 |
| theta5 | Path length (m) | 12 | 0.054 | 0.867 | [-0.101, 2.215] | 0.12939 | 1 | 2/0/10 |
| theta5 | Worker P95 (ms) | 12 | 1.406 | 2.572 | [-1.159, 7.302] | 0.20361 | 1 | 3/0/9 |
| no_srm | Cylinder gap (m) | 12 | -0.005 | -0.004 | [-0.049, 0.047] | 0.62207 | 1 | 6/0/6 |
| no_srm | Wall gap (m) | 12 | -0.002 | -0.160 | [-0.413, 0.031] | 0.46973 | 1 | 5/0/7 |
| no_srm | Peak realized risk | 12 | 0.007 | 0.006 | [-0.047, 0.057] | 0.8501 | 1 | 6/0/6 |
| no_srm | Integrated realized risk | 12 | 0.820 | 0.813 | [-0.298, 1.961] | 0.15137 | 1 | 2/0/10 |
| no_srm | Verified arrival (s) | 12 | -0.285 | -0.402 | [-2.260, 1.478] | 0.62207 | 1 | 8/0/4 |
| no_srm | Penalized arrival (s) | 12 | -0.226 | -0.021 | [-1.747, 1.695] | 0.78968 | 1 | 7/1/4 |
| no_srm | Path length (m) | 12 | -0.017 | -0.246 | [-0.811, 0.170] | 0.33936 | 1 | 8/0/4 |
| no_srm | Worker P95 (ms) | 12 | 0.893 | 0.398 | [-5.456, 6.638] | 1 | 1 | 6/0/6 |

| Variant | Adaptive unsafe → variant safe | Adaptive safe → variant unsafe | Both safe | Both unsafe |
|---|---:|---:|---:|---:|
| theta0 | 0 | 0 | 11 | 1 |
| theta5 | 0 | 1 | 10 | 1 |
| no_srm | 0 | 0 | 11 | 1 |

[Full paired tables, including scenario tests](stats_nominal/paired_statistical_summary.csv) · [Full frozen stratified summary](stats_nominal/statistical_summary.json) · [Pooled matched tests and excluded keys](stats_nominal/pooled_paired_comparisons.json)

### Impaired | 48 trials, 12 matched cells

Safe arrivals were adaptive 10/12, theta0 10/12, theta5 8/12, no_srm 11/12. No pooled continuous comparison met Holm-adjusted p < 0.05.

Theta 5 minus adaptive had a matched median arrival delta of -0.661 s across 12 verified arrival pairs and a matched median cylinder-gap delta of -0.002 m. The Holm-adjusted p-values were 1 and 1, respectively. No SRM minus adaptive had a matched median integrated-risk delta of 0.616 loss s with Holm-adjusted p = 1.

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

| Variant | Outcome | n | Median Δ | Mean Δ | Mean Δ bootstrap 95% CI | Wilcoxon p | Holm p | W/T/L |
|---|---|---:|---:|---:|---|---:|---:|---:|
| theta0 | Cylinder gap (m) | 12 | -0.011 | -0.081 | [-0.207, 0.008] | 0.15137 | 1 | 3/0/9 |
| theta0 | Wall gap (m) | 12 | -0.009 | -0.007 | [-0.171, 0.194] | 0.67725 | 1 | 5/0/7 |
| theta0 | Peak realized risk | 12 | 0.020 | 0.094 | [-0.011, 0.227] | 0.2334 | 1 | 3/0/9 |
| theta0 | Integrated realized risk | 12 | 0.041 | 0.658 | [-1.177, 2.786] | 0.67725 | 1 | 5/0/7 |
| theta0 | Verified arrival (s) | 12 | -0.554 | 0.204 | [-4.852, 4.980] | 0.46973 | 1 | 9/0/3 |
| theta0 | Penalized arrival (s) | 12 | -0.459 | 0.621 | [-13.670, 15.845] | 0.53369 | 1 | 8/1/3 |
| theta0 | Path length (m) | 12 | -0.028 | 0.020 | [-0.621, 0.736] | 0.90967 | 1 | 6/0/6 |
| theta0 | Worker P95 (ms) | 12 | -0.354 | -0.671 | [-7.200, 6.944] | 0.62207 | 1 | 7/0/5 |
| theta5 | Cylinder gap (m) | 12 | -0.002 | -0.053 | [-0.170, 0.042] | 0.8501 | 1 | 6/0/6 |
| theta5 | Wall gap (m) | 12 | 0.004 | 0.212 | [-0.006, 0.472] | 0.33936 | 1 | 8/0/4 |
| theta5 | Peak realized risk | 12 | 0.022 | 0.031 | [-0.049, 0.120] | 0.67725 | 1 | 5/0/7 |
| theta5 | Integrated realized risk | 12 | -0.046 | 0.871 | [-1.282, 3.273] | 0.90967 | 1 | 6/0/6 |
| theta5 | Verified arrival (s) | 12 | -0.661 | -0.308 | [-4.995, 4.354] | 0.46973 | 1 | 9/0/3 |
| theta5 | Penalized arrival (s) | 12 | -0.175 | 8.911 | [-3.573, 25.101] | 0.87848 | 1 | 7/2/3 |
| theta5 | Path length (m) | 12 | -0.028 | -0.279 | [-0.804, 0.232] | 0.33936 | 1 | 7/0/5 |
| theta5 | Worker P95 (ms) | 12 | -0.435 | 1.669 | [-3.196, 7.743] | 0.8501 | 1 | 6/0/6 |
| no_srm | Cylinder gap (m) | 12 | -0.012 | -0.011 | [-0.065, 0.043] | 0.51855 | 1 | 5/0/7 |
| no_srm | Wall gap (m) | 12 | 0.003 | 0.196 | [0.009, 0.409] | 0.2334 | 1 | 7/0/5 |
| no_srm | Peak realized risk | 12 | 0.006 | 0.037 | [-0.036, 0.119] | 0.7334 | 1 | 6/0/6 |
| no_srm | Integrated realized risk | 12 | 0.616 | 0.167 | [-1.278, 1.341] | 0.30127 | 1 | 3/0/9 |
| no_srm | Verified arrival (s) | 12 | -1.065 | -2.592 | [-6.583, 0.348] | 0.30127 | 1 | 7/0/5 |
| no_srm | Penalized arrival (s) | 12 | -1.065 | -5.943 | [-14.664, -0.126] | 0.13067 | 1 | 7/1/4 |
| no_srm | Path length (m) | 12 | -0.053 | -0.553 | [-1.252, 0.048] | 0.33936 | 1 | 7/0/5 |
| no_srm | Worker P95 (ms) | 12 | 2.835 | 1.975 | [-3.380, 8.148] | 0.56934 | 1 | 4/0/8 |

| Variant | Adaptive unsafe → variant safe | Adaptive safe → variant unsafe | Both safe | Both unsafe |
|---|---:|---:|---:|---:|
| theta0 | 1 | 1 | 9 | 1 |
| theta5 | 0 | 2 | 8 | 2 |
| no_srm | 1 | 0 | 10 | 1 |

[Full paired tables, including scenario tests](stats_impaired/paired_statistical_summary.csv) · [Full frozen stratified summary](stats_impaired/statistical_summary.json) · [Pooled matched tests and excluded keys](stats_impaired/pooled_paired_comparisons.json)

### Combined | 96 trials, 24 matched cells

Safe arrivals were adaptive 21/24, theta0 21/24, theta5 18/24, no_srm 22/24. No pooled continuous comparison met Holm-adjusted p < 0.05.

Theta 5 minus adaptive had a matched median arrival delta of 0.145 s across 24 verified arrival pairs and a matched median cylinder-gap delta of -0.002 m. The Holm-adjusted p-values were 1 and 1, respectively. No SRM minus adaptive had a matched median integrated-risk delta of 0.660 loss s with Holm-adjusted p = 1.

| Scope | Variant | Safe / n [Wilson 95% CI] | Circle gap m median [Q1, Q3] / worst | Risk peak | Risk integral | Arrival s | Penalized s | Path m | Worker P95 ms | Accepted % | Status 8 above / breached |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| overall | adaptive | 21/24 [0.690, 0.957] | 0.482 [0.208, 0.563] / -0.082 | 0.694 | 4.235 | 23.520 | 23.520 | 5.763 | 51.044 | 100.000 | 24 / 82 |
| overall | theta0 | 21/24 [0.690, 0.957] | 0.409 [0.158, 0.568] / -0.105 | 0.676 | 5.917 | 24.805 | 24.805 | 5.931 | 52.288 | 100.000 | 16 / 141 |
| overall | theta5 | 18/24 [0.551, 0.880] | 0.486 [0.131, 0.674] / -0.103 | 0.707 | 4.316 | 23.121 | 23.121 | 5.395 | 53.780 | 100.000 | 23 / 181 |
| overall | no_srm | 22/24 [0.742, 0.977] | 0.435 [0.246, 0.534] / -0.087 | 0.684 | 6.574 | 24.352 | 24.352 | 5.685 | 57.077 | 100.000 | 34 / 40 |
| crossing | adaptive | 8/8 [0.676, 1.000] | 0.569 [0.461, 0.800] / 0.224 | 0.414 | 2.734 | 21.283 | 21.283 | 5.238 | 44.371 | 100.000 | 5 / 0 |
| crossing | theta0 | 7/8 [0.529, 0.978] | 0.548 [0.348, 0.760] / -0.099 | 0.447 | 2.972 | 20.707 | 20.707 | 5.251 | 37.388 | 100.000 | 7 / 40 |
| crossing | theta5 | 8/8 [0.676, 1.000] | 0.685 [0.493, 0.773] / 0.177 | 0.284 | 1.915 | 20.801 | 20.801 | 5.278 | 46.012 | 100.000 | 9 / 0 |
| crossing | no_srm | 8/8 [0.676, 1.000] | 0.561 [0.348, 0.765] / 0.268 | 0.432 | 2.906 | 21.891 | 21.891 | 5.524 | 48.481 | 100.000 | 9 / 0 |
| dual | adaptive | 6/8 [0.409, 0.929] | 0.206 [0.129, 0.444] / -0.082 | 0.815 | 9.920 | 40.549 | 40.549 | 9.212 | 74.574 | 99.736 | 13 / 46 |
| dual | theta0 | 6/8 [0.409, 0.929] | 0.213 [0.081, 0.485] / -0.105 | 0.809 | 9.614 | 42.047 | 42.047 | 9.946 | 59.533 | 99.934 | 6 / 76 |
| dual | theta5 | 5/8 [0.306, 0.863] | 0.286 [-0.083, 0.561] / -0.103 | 0.746 | 13.289 | 44.051 | 55.297 | 9.465 | 76.126 | 99.373 | 11 / 118 |
| dual | no_srm | 7/8 [0.529, 0.978] | 0.298 [0.112, 0.459] / -0.053 | 0.742 | 11.265 | 36.080 | 36.080 | 8.689 | 64.393 | 98.632 | 19 / 25 |
| mixed | adaptive | 7/8 [0.529, 0.978] | 0.482 [0.355, 0.516] / -0.076 | 0.755 | 4.235 | 23.520 | 23.520 | 5.232 | 49.854 | 100.000 | 6 / 36 |
| mixed | theta0 | 8/8 [0.676, 1.000] | 0.467 [0.243, 0.505] / 0.049 | 0.756 | 4.641 | 22.641 | 22.641 | 5.265 | 49.733 | 100.000 | 3 / 25 |
| mixed | theta5 | 5/8 [0.306, 0.863] | 0.466 [-0.010, 0.509] / -0.086 | 0.825 | 4.316 | 23.121 | 23.121 | 5.233 | 48.644 | 100.000 | 3 / 63 |
| mixed | no_srm | 7/8 [0.529, 0.978] | 0.461 [0.350, 0.515] / -0.087 | 0.766 | 6.102 | 24.697 | 24.697 | 5.491 | 53.287 | 100.000 | 6 / 15 |

| Variant | Outcome | n | Median Δ | Mean Δ | Mean Δ bootstrap 95% CI | Wilcoxon p | Holm p | W/T/L |
|---|---|---:|---:|---:|---|---:|---:|---:|
| theta0 | Cylinder gap (m) | 24 | -0.004 | -0.026 | [-0.097, 0.027] | 0.92181 | 1 | 11/0/13 |
| theta0 | Wall gap (m) | 24 | -0.004 | -0.033 | [-0.144, 0.085] | 0.62309 | 1 | 12/0/12 |
| theta0 | Peak realized risk | 24 | 0.004 | 0.040 | [-0.021, 0.114] | 0.68399 | 1 | 11/0/13 |
| theta0 | Integrated realized risk | 24 | 0.041 | 1.195 | [-0.386, 3.092] | 0.45587 | 1 | 10/0/14 |
| theta0 | Verified arrival (s) | 24 | -0.386 | 1.196 | [-2.677, 5.870] | 0.60331 | 1 | 15/0/9 |
| theta0 | Penalized arrival (s) | 24 | -0.309 | 1.214 | [-6.811, 9.671] | 0.48517 | 1 | 14/2/8 |
| theta0 | Path length (m) | 24 | -0.006 | 0.343 | [-0.444, 1.378] | 0.78984 | 1 | 12/0/12 |
| theta0 | Worker P95 (ms) | 24 | -0.361 | -2.461 | [-6.287, 1.885] | 0.20762 | 1 | 14/0/10 |
| theta5 | Cylinder gap (m) | 24 | -0.002 | -0.015 | [-0.085, 0.042] | 0.98881 | 1 | 12/0/12 |
| theta5 | Wall gap (m) | 24 | 0.000 | -0.003 | [-0.194, 0.181] | 0.54567 | 1 | 13/0/11 |
| theta5 | Peak realized risk | 24 | -0.003 | -0.003 | [-0.055, 0.050] | 0.81154 | 1 | 13/0/11 |
| theta5 | Integrated realized risk | 24 | 0.025 | 1.295 | [-0.461, 3.338] | 0.58381 | 1 | 11/0/13 |
| theta5 | Verified arrival (s) | 24 | 0.145 | 2.573 | [-1.220, 7.072] | 0.52706 | 1 | 11/0/13 |
| theta5 | Penalized arrival (s) | 24 | 0.014 | 7.932 | [0.208, 17.096] | 0.27358 | 1 | 9/3/12 |
| theta5 | Path length (m) | 24 | 0.012 | 0.294 | [-0.308, 1.093] | 0.72574 | 1 | 9/0/15 |
| theta5 | Worker P95 (ms) | 24 | 0.569 | 2.120 | [-1.150, 5.869] | 0.31651 | 1 | 9/0/15 |
| no_srm | Cylinder gap (m) | 24 | -0.012 | -0.008 | [-0.043, 0.028] | 0.50877 | 1 | 11/0/13 |
| no_srm | Wall gap (m) | 24 | -0.000 | 0.018 | [-0.155, 0.179] | 0.7683 | 1 | 12/0/12 |
| no_srm | Peak realized risk | 24 | 0.006 | 0.022 | [-0.023, 0.070] | 0.60331 | 1 | 12/0/12 |
| no_srm | Integrated realized risk | 24 | 0.660 | 0.490 | [-0.424, 1.325] | 0.064649 | 1 | 5/0/19 |
| no_srm | Verified arrival (s) | 24 | -0.360 | -1.497 | [-3.673, 0.318] | 0.22919 | 1 | 15/0/9 |
| no_srm | Penalized arrival (s) | 24 | -0.285 | -2.982 | [-7.657, 0.168] | 0.18856 | 1 | 14/2/8 |
| no_srm | Path length (m) | 24 | -0.037 | -0.399 | [-0.851, -0.017] | 0.21822 | 1 | 15/0/9 |
| no_srm | Worker P95 (ms) | 24 | 1.751 | 1.187 | [-2.946, 5.501] | 0.68399 | 1 | 10/0/14 |

| Variant | Adaptive unsafe → variant safe | Adaptive safe → variant unsafe | Both safe | Both unsafe |
|---|---:|---:|---:|---:|
| theta0 | 1 | 1 | 20 | 2 |
| theta5 | 0 | 3 | 18 | 3 |
| no_srm | 1 | 0 | 21 | 2 |

[Full paired tables, including scenario tests](stats_all/paired_statistical_summary.csv) · [Full frozen stratified summary](stats_all/statistical_summary.json) · [Pooled matched tests and excluded keys](stats_all/pooled_paired_comparisons.json)

## Unsafe arrivals, timeouts and execution exceptions

14 attempts met the exception rule. 0 attempts timed out.

| Trial | Outcome | Verified arrival | Circle / wall gap (m) | Arrival / penalty (s) | Reason |
|---|---|---|---|---|---|
| mixed_seed00_nominal_theta5 | goal_reached | yes | -0.018 / 0.251 | 35.584 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed03_nominal_adaptive | goal_reached | yes | -0.082 / 0.253 | 47.891 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed03_nominal_theta0 | goal_reached | yes | -0.105 / 0.281 | 52.477 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed03_nominal_theta5 | goal_reached | yes | -0.103 / 0.268 | 84.315 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed03_nominal_no_srm | goal_reached | yes | -0.053 / 0.270 | 43.321 / 90.000 | Cylinder gap below 0.02 m |
| mixed_seed00_impaired_adaptive | goal_reached | yes | -0.076 / 0.460 | 38.023 / 90.000 | Cylinder gap below 0.02 m |
| mixed_seed00_impaired_theta5 | goal_reached | yes | -0.008 / 0.245 | 35.195 / 90.000 | Cylinder gap below 0.02 m |
| mixed_seed00_impaired_no_srm | goal_reached | yes | -0.087 / 0.238 | 41.344 / 90.000 | Cylinder gap below 0.02 m |
| crossing_seed01_impaired_theta0 | goal_reached | yes | -0.099 / 0.208 | 38.892 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed02_impaired_theta5 | goal_reached | yes | -0.099 / 1.492 | 45.192 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed03_impaired_adaptive | goal_reached | yes | -0.071 / 0.243 | 53.108 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed03_impaired_theta0 | goal_reached | yes | -0.083 / 0.260 | 47.229 / 90.000 | Cylinder gap below 0.02 m |
| dual_seed03_impaired_theta5 | goal_reached | yes | -0.078 / 0.248 | 49.371 / 90.000 | Cylinder gap below 0.02 m |
| mixed_seed03_impaired_theta5 | goal_reached | yes | -0.086 / 1.296 | 30.748 / 90.000 | Cylinder gap below 0.02 m |

## Bifurcation spotlights

The supplied spotlights rank valid cells with at least three safe variants by cylinder-gap spread, then peak-risk spread. The mechanism figures prioritize all-four-safe cells with an accepted, logged adaptive theta 1.5–2.0 s before CPA. They use the frozen shortlist when it has an eligible cell in that safety tier and apply the same separation ranking in the full block if needed. Each example illustrates a divergence in closed-loop response. The selected divergence is an outcome-conditioned example, so aggregate conclusions come from the full matched blocks.

### Nominal

| Scenario / seed | Variant | Safe | CPA target | CPA ROS (s) | Cylinder gap (m) | Peak risk | Path (m) |
|---|---|---|---|---:|---:|---:|---:|
| dual / 01 | adaptive | yes | r3_a | 26.601000 | 0.210 | 0.812 | 8.832 |
| dual / 01 | theta0 | yes | r3_b | 47.801000 | 0.135 | 0.862 | 18.564 |
| dual / 01 | theta5 | yes | r3_a | 20.761000 | 0.508 | 0.490 | 9.108 |
| dual / 01 | no_srm | yes | r3_b | 31.941000 | 0.424 | 0.651 | 8.701 |
| crossing / 00 | adaptive | yes | r3_a | 13.501000 | 0.558 | 0.428 | 5.162 |
| crossing / 00 | theta0 | yes | r3_a | 14.501000 | 0.690 | 0.279 | 5.108 |
| crossing / 00 | theta5 | yes | r3_a | 13.701000 | 0.572 | 0.411 | 5.169 |
| crossing / 00 | no_srm | yes | r3_a | 13.601000 | 0.429 | 0.588 | 5.164 |
| crossing / 03 | adaptive | yes | r3_a | 28.081000 | 0.224 | 0.798 | 9.049 |
| crossing / 03 | theta0 | yes | r3_a | 28.181000 | 0.373 | 0.651 | 9.101 |
| crossing / 03 | theta5 | yes | r3_a | 23.801000 | 0.177 | 0.834 | 8.384 |
| crossing / 03 | no_srm | yes | r3_a | 22.661000 | 0.268 | 0.761 | 9.041 |

The figure uses dual/00 with 4/4 safe arrivals and 0.142 m spread in closest cylinder clearance. The adaptive decision was at ROS 15.063 s, 1.78 s before its CPA. The critical horizon step was 1.3 s for truth cylinder r3_b, with logged theta 2.047. The upper loss quartile receives 46.0% of the adaptive weight, compared with 25.0% at theta 0 and 71.8% at theta 5. The closest spatial track match was 0.013 m from the truth position at horizon origin. The search used the full matched block because the frozen shortlist lacked a cell in this safety tier with a logged adaptive decision in the requested window.

[Full nominal spotlight and per-target timestamps](bifurcation_spotlights_nominal.json)

### Impaired

| Scenario / seed | Variant | Safe | CPA target | CPA ROS (s) | Cylinder gap (m) | Peak risk | Path (m) |
|---|---|---|---|---:|---:|---:|---:|
| crossing / 01 | adaptive | yes | r3_a | 17.901000 | 0.580 | 0.400 | 5.911 |
| crossing / 01 | theta0 | no | r3_a | 20.501000 | -0.099 | 1.000 | 6.630 |
| crossing / 01 | theta5 | yes | r3_a | 16.101000 | 0.706 | 0.263 | 5.285 |
| crossing / 01 | no_srm | yes | r3_a | 17.901000 | 0.720 | 0.250 | 5.339 |
| mixed / 03 | adaptive | yes | r3_a | 11.841000 | 0.488 | 0.562 | 5.265 |
| mixed / 03 | theta0 | yes | r3_a | 11.741000 | 0.483 | 0.567 | 5.288 |
| mixed / 03 | theta5 | no | r3_a | 21.801000 | -0.086 | 0.973 | 5.510 |
| mixed / 03 | no_srm | yes | r3_a | 11.841000 | 0.446 | 0.609 | 5.217 |
| crossing / 00 | adaptive | yes | r3_a | 13.901000 | 0.495 | 0.507 | 5.315 |
| crossing / 00 | theta0 | yes | r3_a | 14.001000 | 0.406 | 0.615 | 5.315 |
| crossing / 00 | theta5 | yes | r3_a | 14.601000 | 0.664 | 0.306 | 5.271 |
| crossing / 00 | no_srm | yes | r3_a | 16.701000 | 0.312 | 0.718 | 5.708 |

The figure uses mixed/01 with 4/4 safe arrivals and 0.261 m spread in closest cylinder clearance. The adaptive decision was at ROS 7.078 s, 1.76 s before its CPA. The critical horizon step was 1.1 s for truth cylinder r3_a, with logged theta 1.811. The upper loss quartile receives 43.5% of the adaptive weight, compared with 25.0% at theta 0 and 71.8% at theta 5. The closest spatial track match was 0.018 m from the truth position at horizon origin. The search used the full matched block because the frozen shortlist lacked a cell in this safety tier with a logged adaptive decision in the requested window.

[Full impaired spotlight and per-target timestamps](bifurcation_spotlights_impaired.json)

## Figures

1. **Engineering upgrade.** Safe arrivals rose from 10/14 to 13/14 on the nominal historical pairs and from 1/4 to 3/4 on the hard impaired historical pairs. Above-floor and breached-floor status 8 counts fell from 147 to 32 and 1174 to 73, respectively. Exp 71 worker P95 stayed below 80 ms across 18/18 pairs. Exp 71 applied its fixes together. [Figure 1](figures/fig1_engineering_upgrade_67_vs_71.png)
2. **Ablation distributions.** The two conditions show where the same matched scenarios produce different clearance or risk, and the safe-arrival counts put any arrival-time advantage in context. Gray connectors preserve individual pairings. [Figure 2](figures/fig2_ablation_summary_96trials.png)
3. **CPA-aligned encounters.** Each trial is centered on its own exact continuous cylinder CPA. Lines and bands give the median and IQR at each supported time. The adaptive median cylinder gap at CPA was 0.466 m nominal and 0.491 m impaired. Coverage can shrink near either end of the window. The manifest includes support counts at every plotted time. [Figure 3](figures/fig3_cpa_aligned_curves.png)
4. **Decision anatomy.** Logged horizons show the plans available around the decision, and the discrete weight curves show how adaptive theta changes the weight assigned to high-loss samples. Realized gap and risk follow the executed motion and supported ground truth. [Figure 4 nominal](figures/fig4_decision_keyframe_breakdown.png) · [Figure 4b impaired](figures/fig4b_decision_keyframe_impaired.png)

[Figure provenance, source hashes and exact ROS timestamps](figures/figure_manifest.json)

## Interpretation and limits

The complete matched lattice supports direct comparison of the four frozen configurations. Twelve cells per condition limit Holm-corrected power, and the per-scenario estimates are especially coarse. The combined scope weights both conditions equally and treats each scenario/condition/seed cell as a sampled pair in the frozen inference. Seeds recur across conditions, while the cell bootstrap treats sampled pairs as independent. The combined results are exploratory. A non-significant comparison leaves the magnitude and direction uncertain.

The plotted post-hoc loss is one fixed proxy based on the executed robot and ground-truth cylinders. Wall clearance contributes to safe-arrival classification. CPA alignment removes absolute encounter timing, and the time-varying bands describe observed heterogeneity. The keyframe uses a spatial match between a perception track and a truth cylinder. It illustrates the weighting mechanism at an observed decision and cannot establish an isolated causal chain from theta to clearance.

Exp 71 recorded upstream perception breaches in mixed/00 nominal and dual/02 impaired. Its report documents those episodes and the bundled engineering upgrade independently of the Exp 72 treatment comparisons. The historical impaired suite is a selected hard suite. Its rates describe those 4 pairs. [Exp 71 report](../71_isolated_engineering_fixes_20261205/REPORT.md)
