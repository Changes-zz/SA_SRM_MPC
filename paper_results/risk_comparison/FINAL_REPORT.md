# Five risk-measure baselines compared with SA_SRM_MPC

**Coverage:** 120/120 standard trials, 18/18 stress trials, and 1/1 independent timing audit. All included trials have complete supported truth. 

The standard design comprises six implementations and the available scenarios, and five matched cells per scenario: one nominal run (seed 1) and four impaired seeds (4401–4404, 4501–4504, 4601–4604, or 4701–4704). Standard impairment is 0.01 m scan noise and 0.05 s delay. Stress uses 0.04 m and 0.12 s with one distinct seed per scenario (5401, 5501, 5601). All use scene1, motion mode, 90 s limit, and 0.28 m/s speed limit. The additional Groot repeat is a timing audit, excluded from standard and stress comparisons.

Safe arrival requires a truth-confirmed goal, complete trajectory and obstacle truth, and at least 0.02 m cylinder and wall surface clearance. Collision means either clearance is negative; near-miss means the smallest clearance is nonnegative but below 0.02 m. A collision and a timeout can occur in the same trial. Arrival means and SDs use all truth-confirmed arrivals, including arrivals with a collision; they exclude timeouts. Risk integrals cover the executed trajectory and are not normalized by duration. SDs are sample SDs (n − 1).

## Combined standard and stress headline

| Method | Standard safe | Stress safe | Combined safe | Collisions | Timeouts | Arrival mean ± SD (s) | Worst cylinder gap (m) | Mean / max trial worker P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| SA_SRM_MPC | 20/20 | 2/3 | 22/23 | 1 | 0 | 23.95 ± 10.29 | -0.071 | 39.49 / 61.05 |
| Zhu2019_CC_MPC | 20/20 | 1/3 | 21/23 | 1 | 1 | 23.51 ± 14.57 | -0.105 | 34.56 / 54.32 |
| Groot2021_S_MPCC | 17/20 | 0/3 | 17/23 | 4 | 3 | 28.78 ± 8.30 | -0.104 | 70.66 / 78.52 |
| Hakobyan2019_CVaR_MPC | 20/20 | 2/3 | 22/23 | 1 | 0 | 24.12 ± 10.11 | -0.075 | 51.09 / 70.87 |
| Hakobyan2023_DR_MPC | 16/20 | 1/3 | 17/23 | 3 | 4 | 39.73 ± 18.25 | -0.100 | 59.92 / 78.42 |
| Hakobyan2023_DR_MPC_a80 | 20/20 | 2/3 | 22/23 | 0 | 1 | 27.89 ± 13.79 | 0.164 | 47.87 / 76.85 |

## Standard: all, nominal, and impaired

Counts vary with the number of completed scenarios. Gap columns are surface clearances; wall and cylinder worst values are separate. Crossing yaw is computed only in crossing runs and uses the maximum signed angle before y = 1.2 m; values near ±180° are sensitive to angle wrapping.

| Method | Regime | Safe | C / T | Arrival mean ± SD; median (s) | Cylinder mean ± SD; worst (m) | Worst wall (m) | Truth risk mean ± SD | Crossing yaw mean ± SD (°) | Low-speed mean ± SD (s) | Mean SLSQP success (%) | Worker P95 mean / max (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| SA_SRM_MPC | all | 20/20 | 0 / 0 | 20.41 ± 2.82; 19.48 | 0.65 ± 0.60; 0.191 | 1.113 | 4.19 ± 3.26 | 73.36 ± 96.06 | 0.56 ± 0.67 | 99.6 | 37.11 / 54.40 |
| SA_SRM_MPC | nominal | 4/4 | 0 / 0 | 18.97 ± 0.38; 18.96 | 0.64 ± 0.61; 0.296 | 1.687 | 3.33 ± 2.28 | 2.48 ± — | 0.17 ± 0.16 | 99.7 | 34.71 / 41.75 |
| SA_SRM_MPC | impaired | 16/16 | 0 / 0 | 20.77 ± 3.06; 19.59 | 0.65 ± 0.62; 0.191 | 1.113 | 4.40 ± 3.50 | 91.08 ± 101.04 | 0.66 ± 0.72 | 99.5 | 37.71 / 54.40 |
| Zhu2019_CC_MPC | all | 20/20 | 0 / 0 | 19.30 ± 0.32; 19.32 | 0.67 ± 0.61; 0.268 | 1.640 | 3.30 ± 2.00 | 3.99 ± 0.42 | 0.28 ± 0.18 | 99.6 | 31.92 / 37.82 |
| Zhu2019_CC_MPC | nominal | 4/4 | 0 / 0 | 19.13 ± 0.41; 19.16 | 0.68 ± 0.67; 0.334 | 1.689 | 3.26 ± 2.21 | 3.57 ± — | 0.42 ± 0.29 | 99.6 | 32.06 / 37.55 |
| Zhu2019_CC_MPC | impaired | 16/16 | 0 / 0 | 19.34 ± 0.30; 19.34 | 0.67 ± 0.62; 0.268 | 1.640 | 3.31 ± 2.02 | 4.10 ± 0.40 | 0.25 ± 0.14 | 99.6 | 31.89 / 37.82 |
| Groot2021_S_MPCC | all | 17/20 | 2 / 0 | 28.78 ± 8.30; 27.53 | 0.69 ± 0.57; -0.088 | 0.669 | 5.71 ± 5.07 | 178.86 ± 0.86 | 3.13 ± 3.75 | 77.4 | 72.63 / 78.52 |
| Groot2021_S_MPCC | nominal | 4/4 | 0 / 0 | 26.08 ± 6.25; 25.65 | 0.78 ± 0.63; 0.357 | 1.227 | 4.63 ± 3.76 | 179.12 ± — | 2.73 ± 2.44 | 81.0 | 71.36 / 78.23 |
| Groot2021_S_MPCC | impaired | 13/16 | 2 / 0 | 29.45 ± 8.77; 27.82 | 0.67 ± 0.57; -0.088 | 0.669 | 5.98 ± 5.41 | 178.80 ± 0.98 | 3.24 ± 4.07 | 76.5 | 72.95 / 78.52 |
| Hakobyan2019_CVaR_MPC | all | 20/20 | 0 / 0 | 20.96 ± 3.68; 19.36 | 0.69 ± 0.60; 0.276 | 1.625 | 3.82 ± 2.83 | 5.35 ± 0.53 | 0.60 ± 0.53 | 98.5 | 51.17 / 70.87 |
| Hakobyan2019_CVaR_MPC | nominal | 4/4 | 0 / 0 | 19.46 ± 0.32; 19.42 | 0.71 ± 0.67; 0.364 | 1.677 | 3.13 ± 2.14 | 5.90 ± — | 0.70 ± 0.06 | 98.5 | 50.53 / 66.87 |
| Hakobyan2019_CVaR_MPC | impaired | 16/16 | 0 / 0 | 21.33 ± 4.04; 19.30 | 0.68 ± 0.60; 0.276 | 1.625 | 3.99 ± 3.02 | 5.22 ± 0.50 | 0.58 ± 0.59 | 98.6 | 51.33 / 70.87 |
| Hakobyan2023_DR_MPC | all | 16/20 | 3 / 2 | 38.08 ± 17.24; 34.93 | 0.66 ± 0.66; -0.100 | 0.196 | 8.21 ± 8.88 | 178.60 ± 0.79 | 5.94 ± 12.97 | 93.5 | 61.14 / 78.42 |
| Hakobyan2023_DR_MPC | nominal | 3/4 | 0 / 1 | 32.58 ± 16.09; 27.26 | 0.72 ± 0.69; 0.225 | 0.203 | 10.22 ± 12.58 | 178.04 ± — | 15.12 ± 28.21 | 89.2 | 60.21 / 78.42 |
| Hakobyan2023_DR_MPC | impaired | 13/16 | 3 / 1 | 39.18 ± 17.79; 36.97 | 0.64 ± 0.68; -0.100 | 0.196 | 7.71 ± 8.18 | 178.73 ± 0.83 | 3.64 ± 5.08 | 94.6 | 61.37 / 77.85 |
| Hakobyan2023_DR_MPC_a80 | all | 20/20 | 0 / 0 | 24.97 ± 9.76; 19.43 | 0.73 ± 0.56; 0.357 | 0.268 | 5.15 ± 4.83 | 74.71 ± 94.49 | 1.43 ± 2.49 | 98.8 | 47.57 / 76.85 |
| Hakobyan2023_DR_MPC_a80 | nominal | 4/4 | 0 / 0 | 21.34 ± 4.27; 19.42 | 0.74 ± 0.64; 0.408 | 1.649 | 3.76 ± 3.20 | 5.47 ± — | 0.79 ± 0.75 | 99.3 | 44.37 / 56.40 |
| Hakobyan2023_DR_MPC_a80 | impaired | 16/16 | 0 / 0 | 25.87 ± 10.62; 19.48 | 0.73 ± 0.57; 0.357 | 0.268 | 5.50 ± 5.18 | 92.02 ± 99.54 | 1.59 ± 2.76 | 98.7 | 48.37 / 76.85 |

## Stress: 0.04 m noise, 0.12 s delay

| Method | Safe | C / T | Arrival mean ± SD (s) | Cylinder mean ± SD; worst (m) | Worst wall (m) | Truth risk mean ± SD | Low speed mean ± SD (s) | SLSQP success (%) | Worker P95 mean / max (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| SA_SRM_MPC | 2/3 | 1 / 0 | 47.56 ± 11.25 | 0.28 ± 0.49; -0.071 | 0.799 | 7.70 ± 5.40 | 14.65 ± 5.82 | 71.6 | 55.34 / 61.05 |
| Zhu2019_CC_MPC | 1/3 | 1 / 1 | 65.67 ± 23.44 | 0.48 ± 0.52; -0.105 | 0.196 | 15.15 ± 20.20 | 38.10 ± 30.69 | 60.3 | 52.16 / 54.32 |
| Groot2021_S_MPCC | 0/3 | 2 / 3 | — ± — | 0.00 ± 0.17; -0.104 | 0.239 | 21.51 ± 5.33 | 58.04 ± 7.19 | 19.9 | 57.53 / 61.75 |
| Hakobyan2019_CVaR_MPC | 2/3 | 1 / 0 | 45.19 ± 15.18 | 0.35 ± 0.41; -0.075 | 1.258 | 8.54 ± 7.29 | 12.04 ± 8.57 | 52.0 | 50.54 / 52.47 |
| Hakobyan2023_DR_MPC | 1/3 | 0 / 2 | 69.53 ± — | 0.61 ± 0.58; 0.277 | 0.172 | 4.89 ± 4.74 | 33.38 ± 17.07 | 41.3 | 51.78 / 55.98 |
| Hakobyan2023_DR_MPC_a80 | 2/3 | 0 / 1 | 57.09 ± 17.54 | 0.52 ± 0.47; 0.164 | 0.515 | 9.40 ± 7.48 | 16.23 ± 5.58 | 58.0 | 49.88 / 53.96 |

## Standard per-scenario breakdown

Each scenario–method cell contains one nominal and four impaired runs.

| Scenario | Method | Safe | C / T | Arrival mean (s) | Worst cylinder / wall (m) | Mean truth risk | Mean worker P95 (ms) |
|---|---|---:|---:|---:|---:|---:|---:|
| crossing | SA_SRM_MPC | 5/5 | 0 / 0 | 21.63 | 0.208 / 1.113 | 5.52 | 41.65 |
| crossing | Zhu2019_CC_MPC | 5/5 | 0 / 0 | 19.29 | 0.309 / 1.691 | 3.70 | 35.52 |
| crossing | Groot2021_S_MPCC | 4/5 | 0 / 0 | 28.30 | 0.016 / 0.910 | 5.97 | 77.47 |
| crossing | Hakobyan2019_CVaR_MPC | 5/5 | 0 / 0 | 19.09 | 0.328 / 1.664 | 3.55 | 56.76 |
| crossing | Hakobyan2023_DR_MPC | 4/5 | 1 / 0 | 36.41 | -0.099 / 0.360 | 5.85 | 59.86 |
| crossing | Hakobyan2023_DR_MPC_a80 | 5/5 | 0 / 0 | 22.16 | 0.357 / 1.054 | 4.46 | 52.37 |
| dual | SA_SRM_MPC | 5/5 | 0 / 0 | 21.54 | 0.191 / 1.222 | 6.52 | 45.56 |
| dual | Zhu2019_CC_MPC | 5/5 | 0 / 0 | 19.39 | 0.320 / 1.656 | 4.76 | 37.17 |
| dual | Groot2021_S_MPCC | 3/5 | 2 / 0 | 38.64 | -0.088 / 0.669 | 11.23 | 78.31 |
| dual | Hakobyan2019_CVaR_MPC | 5/5 | 0 / 0 | 25.60 | 0.276 / 1.625 | 7.17 | 63.75 |
| dual | Hakobyan2023_DR_MPC | 3/5 | 2 / 1 | 63.02 | -0.100 / 0.223 | 16.92 | 75.05 |
| dual | Hakobyan2023_DR_MPC_a80 | 5/5 | 0 / 0 | 38.99 | 0.358 / 0.268 | 11.92 | 63.64 |
| mixed | SA_SRM_MPC | 5/5 | 0 / 0 | 19.24 | 0.296 / 1.687 | 4.70 | 39.70 |
| mixed | Zhu2019_CC_MPC | 5/5 | 0 / 0 | 19.30 | 0.268 / 1.640 | 4.73 | 35.22 |
| mixed | Groot2021_S_MPCC | 5/5 | 0 / 0 | 27.55 | 0.445 / 1.141 | 5.63 | 77.00 |
| mixed | Hakobyan2019_CVaR_MPC | 5/5 | 0 / 0 | 19.75 | 0.285 / 1.678 | 4.54 | 61.77 |
| mixed | Hakobyan2023_DR_MPC | 4/5 | 0 / 1 | 36.97 | 0.274 / 0.196 | 10.09 | 63.53 |
| mixed | Hakobyan2023_DR_MPC_a80 | 5/5 | 0 / 0 | 19.50 | 0.405 / 1.652 | 4.23 | 48.28 |
| occlusion | SA_SRM_MPC | 5/5 | 0 / 0 | 19.22 | 1.555 / 1.698 | 0.01 | 21.51 |
| occlusion | Zhu2019_CC_MPC | 5/5 | 0 / 0 | 19.21 | 1.658 / 1.686 | 0.01 | 19.78 |
| occlusion | Groot2021_S_MPCC | 5/5 | 0 / 0 | 20.62 | 1.372 / 1.531 | 0.01 | 57.74 |
| occlusion | Hakobyan2019_CVaR_MPC | 5/5 | 0 / 0 | 19.38 | 1.611 / 1.691 | 0.01 | 22.39 |
| occlusion | Hakobyan2023_DR_MPC | 5/5 | 0 / 0 | 20.69 | 1.705 / 1.667 | 0.01 | 46.12 |
| occlusion | Hakobyan2023_DR_MPC_a80 | 5/5 | 0 / 0 | 19.21 | 1.648 / 1.673 | 0.01 | 26.00 |

## Paired signed-rank comparisons

Two-sided Wilcoxon signed-rank tests compare SA-SRM minus each baseline on matching scenario, condition, and seed. Holm–Bonferroni adjustment is applied across the five baseline comparisons separately for each metric and subset; the metric/subset families are not mutually corrected. The table reports the actual number of available pairs: arrival tests include only pairs where both arrived, without imputation. Collision and timeout counts are supplied separately in the CSV. SciPy uses its default zero-difference treatment and method selection. Statistical significance uses adjusted p < 0.05; no causation or scenario-population generality follows from these tests.

| Subset | Metric | Baseline | Matched cells | N pairs | Median SA − baseline | Raw p | Holm p | Significant |
|---|---|---|---:|---:|---:|---:|---:|---|
| all | arrival_s | Zhu2019_CC_MPC | 20 | 20 | 0.2350 | 0.21617 | 0.43233 | no |
| all | arrival_s | Groot2021_S_MPCC | 20 | 20 | -7.2100 | 0.00000 | 0.00001 | yes |
| all | arrival_s | Hakobyan2019_CVaR_MPC | 20 | 20 | -0.3900 | 0.24549 | 0.43233 | no |
| all | arrival_s | Hakobyan2023_DR_MPC | 20 | 18 | -12.9450 | 0.00001 | 0.00003 | yes |
| all | arrival_s | Hakobyan2023_DR_MPC_a80 | 20 | 20 | -0.4800 | 0.01362 | 0.04085 | yes |
| all | worst_cylinder_gap_m | Zhu2019_CC_MPC | 20 | 20 | -0.0058 | 0.32998 | 0.98995 | no |
| all | worst_cylinder_gap_m | Groot2021_S_MPCC | 20 | 20 | -0.1267 | 0.45238 | 0.98995 | no |
| all | worst_cylinder_gap_m | Hakobyan2019_CVaR_MPC | 20 | 20 | -0.0227 | 0.00831 | 0.03323 | yes |
| all | worst_cylinder_gap_m | Hakobyan2023_DR_MPC | 20 | 20 | -0.0110 | 0.78413 | 0.98995 | no |
| all | worst_cylinder_gap_m | Hakobyan2023_DR_MPC_a80 | 20 | 20 | -0.0812 | 0.00026 | 0.00131 | yes |
| all | posthoc_risk_integral | Zhu2019_CC_MPC | 20 | 20 | 0.0240 | 0.02958 | 0.11830 | no |
| all | posthoc_risk_integral | Groot2021_S_MPCC | 20 | 20 | -0.4101 | 0.00639 | 0.03195 | yes |
| all | posthoc_risk_integral | Hakobyan2019_CVaR_MPC | 20 | 20 | 0.1486 | 0.08255 | 0.24765 | no |
| all | posthoc_risk_integral | Hakobyan2023_DR_MPC | 20 | 20 | -0.8824 | 0.08969 | 0.24765 | no |
| all | posthoc_risk_integral | Hakobyan2023_DR_MPC_a80 | 20 | 20 | 0.0022 | 0.78413 | 0.78413 | no |
| all | low_speed_s | Zhu2019_CC_MPC | 20 | 20 | 0.0725 | 0.21617 | 0.56804 | no |
| all | low_speed_s | Groot2021_S_MPCC | 20 | 20 | -1.2429 | 0.00002 | 0.00010 | yes |
| all | low_speed_s | Hakobyan2019_CVaR_MPC | 20 | 20 | -0.0811 | 0.34881 | 0.56804 | no |
| all | low_speed_s | Hakobyan2023_DR_MPC | 20 | 20 | -0.8385 | 0.00010 | 0.00042 | yes |
| all | low_speed_s | Hakobyan2023_DR_MPC_a80 | 20 | 20 | -0.1766 | 0.18935 | 0.56804 | no |
| all | worker_p95_ms | Zhu2019_CC_MPC | 20 | 20 | 4.8352 | 0.00003 | 0.00006 | yes |
| all | worker_p95_ms | Groot2021_S_MPCC | 20 | 20 | -35.9323 | 0.00000 | 0.00001 | yes |
| all | worker_p95_ms | Hakobyan2019_CVaR_MPC | 20 | 20 | -16.8834 | 0.00005 | 0.00006 | yes |
| all | worker_p95_ms | Hakobyan2023_DR_MPC | 20 | 20 | -23.2364 | 0.00000 | 0.00001 | yes |
| all | worker_p95_ms | Hakobyan2023_DR_MPC_a80 | 20 | 20 | -8.1138 | 0.00002 | 0.00006 | yes |
| impaired | arrival_s | Zhu2019_CC_MPC | 16 | 16 | 0.2700 | 0.10458 | 0.20917 | no |
| impaired | arrival_s | Groot2021_S_MPCC | 16 | 16 | -7.8300 | 0.00003 | 0.00015 | yes |
| impaired | arrival_s | Hakobyan2019_CVaR_MPC | 16 | 16 | -0.1350 | 0.59659 | 0.59659 | no |
| impaired | arrival_s | Hakobyan2023_DR_MPC | 16 | 15 | -13.7500 | 0.00006 | 0.00024 | yes |
| impaired | arrival_s | Hakobyan2023_DR_MPC_a80 | 16 | 16 | -0.4800 | 0.06540 | 0.19620 | no |
| impaired | worst_cylinder_gap_m | Zhu2019_CC_MPC | 16 | 16 | -0.0058 | 0.52817 | 1.00000 | no |
| impaired | worst_cylinder_gap_m | Groot2021_S_MPCC | 16 | 16 | -0.0664 | 0.82089 | 1.00000 | no |
| impaired | worst_cylinder_gap_m | Hakobyan2019_CVaR_MPC | 16 | 16 | -0.0181 | 0.06540 | 0.26160 | no |
| impaired | worst_cylinder_gap_m | Hakobyan2023_DR_MPC | 16 | 16 | -0.0110 | 0.97995 | 1.00000 | no |
| impaired | worst_cylinder_gap_m | Hakobyan2023_DR_MPC_a80 | 16 | 16 | -0.0700 | 0.00336 | 0.01678 | yes |
| impaired | posthoc_risk_integral | Zhu2019_CC_MPC | 16 | 16 | 0.0309 | 0.10458 | 0.41833 | no |
| impaired | posthoc_risk_integral | Groot2021_S_MPCC | 16 | 16 | -0.4146 | 0.02139 | 0.10696 | no |
| impaired | posthoc_risk_integral | Hakobyan2019_CVaR_MPC | 16 | 16 | 0.0658 | 0.25223 | 0.50446 | no |
| impaired | posthoc_risk_integral | Hakobyan2023_DR_MPC | 16 | 16 | -0.8824 | 0.14386 | 0.43158 | no |
| impaired | posthoc_risk_integral | Hakobyan2023_DR_MPC_a80 | 16 | 16 | 0.0005 | 0.89993 | 0.89993 | no |
| impaired | low_speed_s | Zhu2019_CC_MPC | 16 | 16 | 0.2420 | 0.06540 | 0.19620 | no |
| impaired | low_speed_s | Groot2021_S_MPCC | 16 | 16 | -1.1106 | 0.00021 | 0.00107 | yes |
| impaired | low_speed_s | Hakobyan2019_CVaR_MPC | 16 | 16 | 0.0071 | 0.97995 | 1.00000 | no |
| impaired | low_speed_s | Hakobyan2023_DR_MPC | 16 | 16 | -0.8385 | 0.00058 | 0.00232 | yes |
| impaired | low_speed_s | Hakobyan2023_DR_MPC_a80 | 16 | 16 | -0.0444 | 0.56189 | 1.00000 | no |
| impaired | worker_p95_ms | Zhu2019_CC_MPC | 16 | 16 | 5.2092 | 0.00009 | 0.00027 | yes |
| impaired | worker_p95_ms | Groot2021_S_MPCC | 16 | 16 | -35.2882 | 0.00003 | 0.00015 | yes |
| impaired | worker_p95_ms | Hakobyan2019_CVaR_MPC | 16 | 16 | -16.8834 | 0.00058 | 0.00061 | yes |
| impaired | worker_p95_ms | Hakobyan2023_DR_MPC | 16 | 16 | -22.9773 | 0.00003 | 0.00015 | yes |
| impaired | worker_p95_ms | Hakobyan2023_DR_MPC_a80 | 16 | 16 | -7.3644 | 0.00031 | 0.00061 | yes |
| occlusion | arrival_s | Zhu2019_CC_MPC | 5 | 5 | 0.1200 | 1.00000 | 1.00000 | no |
| occlusion | arrival_s | Groot2021_S_MPCC | 5 | 5 | -0.7100 | 0.06250 | 0.31250 | no |
| occlusion | arrival_s | Hakobyan2019_CVaR_MPC | 5 | 5 | 0.0300 | 0.81250 | 1.00000 | no |
| occlusion | arrival_s | Hakobyan2023_DR_MPC | 5 | 5 | -1.5400 | 0.06250 | 0.31250 | no |
| occlusion | arrival_s | Hakobyan2023_DR_MPC_a80 | 5 | 5 | -0.0800 | 1.00000 | 1.00000 | no |
| occlusion | worst_cylinder_gap_m | Zhu2019_CC_MPC | 5 | 5 | -0.0233 | 0.31250 | 1.00000 | no |
| occlusion | worst_cylinder_gap_m | Groot2021_S_MPCC | 5 | 5 | 0.0764 | 0.31250 | 1.00000 | no |
| occlusion | worst_cylinder_gap_m | Hakobyan2019_CVaR_MPC | 5 | 5 | -0.0235 | 0.43750 | 1.00000 | no |
| occlusion | worst_cylinder_gap_m | Hakobyan2023_DR_MPC | 5 | 5 | -0.0334 | 0.06250 | 0.31250 | no |
| occlusion | worst_cylinder_gap_m | Hakobyan2023_DR_MPC_a80 | 5 | 5 | 0.0010 | 1.00000 | 1.00000 | no |
| occlusion | posthoc_risk_integral | Zhu2019_CC_MPC | 5 | 5 | 0.0005 | 0.12500 | 0.50000 | no |
| occlusion | posthoc_risk_integral | Groot2021_S_MPCC | 5 | 5 | -0.0018 | 0.31250 | 0.93750 | no |
| occlusion | posthoc_risk_integral | Hakobyan2019_CVaR_MPC | 5 | 5 | 0.0005 | 0.43750 | 0.93750 | no |
| occlusion | posthoc_risk_integral | Hakobyan2023_DR_MPC | 5 | 5 | 0.0016 | 0.06250 | 0.31250 | no |
| occlusion | posthoc_risk_integral | Hakobyan2023_DR_MPC_a80 | 5 | 5 | 0.0002 | 0.43750 | 0.93750 | no |
| occlusion | low_speed_s | Zhu2019_CC_MPC | 5 | 5 | -0.0023 | 1.00000 | 1.00000 | no |
| occlusion | low_speed_s | Groot2021_S_MPCC | 5 | 5 | -0.2636 | 0.12500 | 0.62500 | no |
| occlusion | low_speed_s | Hakobyan2019_CVaR_MPC | 5 | 5 | 0.0526 | 0.62500 | 1.00000 | no |
| occlusion | low_speed_s | Hakobyan2023_DR_MPC | 5 | 5 | -0.0344 | 0.81250 | 1.00000 | no |
| occlusion | low_speed_s | Hakobyan2023_DR_MPC_a80 | 5 | 5 | 0.1142 | 0.62500 | 1.00000 | no |
| occlusion | worker_p95_ms | Zhu2019_CC_MPC | 5 | 5 | 3.1672 | 0.31250 | 0.62500 | no |
| occlusion | worker_p95_ms | Groot2021_S_MPCC | 5 | 5 | -32.7524 | 0.06250 | 0.31250 | no |
| occlusion | worker_p95_ms | Hakobyan2019_CVaR_MPC | 5 | 5 | 0.2121 | 1.00000 | 1.00000 | no |
| occlusion | worker_p95_ms | Hakobyan2023_DR_MPC | 5 | 5 | -24.5754 | 0.06250 | 0.31250 | no |
| occlusion | worker_p95_ms | Hakobyan2023_DR_MPC_a80 | 5 | 5 | -4.2557 | 0.06250 | 0.31250 | no |

## Risk-measure interpretation

The following are associations in these implementations; the experiment does not isolate the risk formula from all controller and perception choices.

The five baseline implementations use Gaussian VaR, scenario polygons, sample-average CVaR, and two DR-CVaR parameterizations. Occlusion creates natural covariance growth; its outcomes require the eight-second hold-inclusive safety evaluation.

## Exceptional outcomes and diagnostics

- Groot2021_S_MPCC / dual / impaired / seed 4501: collision=True, near-miss=False, timeout=False, outcome=goal_reached, cylinder gap -0.088 m, wall gap 1.070 m.
- Hakobyan2023_DR_MPC / mixed / nominal / seed 1: collision=False, near-miss=False, timeout=True, outcome=timed_out, cylinder gap 0.276 m, wall gap 0.203 m.
- Hakobyan2023_DR_MPC / crossing / impaired / seed 4402: collision=True, near-miss=False, timeout=False, outcome=goal_reached, cylinder gap -0.099 m, wall gap 0.771 m.
- Groot2021_S_MPCC / crossing / impaired / seed 4404: collision=False, near-miss=True, timeout=False, outcome=goal_reached, cylinder gap 0.016 m, wall gap 1.266 m.
- Groot2021_S_MPCC / dual / impaired / seed 4503: collision=True, near-miss=False, timeout=False, outcome=goal_reached, cylinder gap -0.036 m, wall gap 0.669 m.
- Hakobyan2023_DR_MPC / dual / impaired / seed 4503: collision=True, near-miss=False, timeout=False, outcome=goal_reached, cylinder gap -0.093 m, wall gap 0.247 m.
- Hakobyan2023_DR_MPC / dual / impaired / seed 4504: collision=True, near-miss=False, timeout=True, outcome=timed_out, cylinder gap -0.100 m, wall gap 0.289 m.
- Groot2021_S_MPCC / crossing / stress / seed 5401: collision=True, near-miss=False, timeout=True, outcome=timed_out, cylinder gap -0.104 m, wall gap 0.239 m.
- SA_SRM_MPC / dual / stress / seed 5501: collision=True, near-miss=False, timeout=False, outcome=goal_reached, cylinder gap -0.071 m, wall gap 1.322 m.
- Zhu2019_CC_MPC / dual / stress / seed 5501: collision=True, near-miss=False, timeout=False, outcome=goal_reached, cylinder gap -0.105 m, wall gap 0.641 m.
- Groot2021_S_MPCC / dual / stress / seed 5501: collision=True, near-miss=False, timeout=True, outcome=timed_out, cylinder gap -0.093 m, wall gap 1.595 m.
- Hakobyan2019_CVaR_MPC / dual / stress / seed 5501: collision=True, near-miss=False, timeout=False, outcome=goal_reached, cylinder gap -0.075 m, wall gap 1.489 m.
- Hakobyan2023_DR_MPC / dual / stress / seed 5501: collision=False, near-miss=False, timeout=True, outcome=timed_out, cylinder gap 0.277 m, wall gap 0.221 m.
- Hakobyan2023_DR_MPC_a80 / dual / stress / seed 5501: collision=False, near-miss=False, timeout=True, outcome=timed_out, cylinder gap 0.339 m, wall gap 1.332 m.
- Zhu2019_CC_MPC / mixed / stress / seed 5601: collision=False, near-miss=False, timeout=True, outcome=timed_out, cylinder gap 0.895 m, wall gap 0.196 m.
- Groot2021_S_MPCC / mixed / stress / seed 5601: collision=False, near-miss=False, timeout=True, outcome=timed_out, cylinder gap 0.197 m, wall gap 0.863 m.
- Hakobyan2023_DR_MPC / mixed / stress / seed 5601: collision=False, near-miss=False, timeout=True, outcome=timed_out, cylinder gap 0.284 m, wall gap 0.172 m.

Per-method diagnostics below aggregate standard and stress. RTF is measured from watchdog ticks after the first controller request; P95 is a per-trial solver-worker percentile, not a hard bound on every solve.

| Method | Mean SLSQP success (%) | Mean accepted (%) | Worker P95 mean / max (ms) | Worker max across trials (ms) | RTF range | Retained-plan rejections |
|---|---:|---:|---:|---:|---:|---:|
| SA_SRM_MPC | 95.9 | 99.0 | 39.49 / 61.05 | 79.15 | 0.999–1.000 | 8 |
| Zhu2019_CC_MPC | 94.5 | 96.0 | 34.56 / 54.32 | 71.05 | 0.999–1.000 | 1 |
| Groot2021_S_MPCC | 69.9 | 92.9 | 70.66 / 78.52 | 81.79 | 0.999–1.000 | 6 |
| Hakobyan2019_CVaR_MPC | 92.5 | 99.6 | 51.09 / 70.87 | 77.61 | 0.999–1.000 | 3 |
| Hakobyan2023_DR_MPC | 86.7 | 94.6 | 59.92 / 78.42 | 80.79 | 0.999–1.000 | 5 |
| Hakobyan2023_DR_MPC_a80 | 93.5 | 100.0 | 47.87 / 76.85 | 78.10 | 0.999–1.000 | 0 |

## Groot timing audit

The CPU-isolated repeat worker P95 was **77.40 ms**, versus **77.36 ms** in the Exp 89 pilot that overlapped analysis/test activity. The corresponding watchdog RTFs were 0.9996 and 0.9996. This single repeat is an audit, not evidence that CPU contention has no effect, and is excluded from the standard and stress trial counts.

## Methodological boundaries

- A small set of fixed scenarios and only one stress seed per scenario limit generalization. The four impaired seeds within a scenario are repeated perturbations, not independent draws of environments; Wilcoxon p-values assume independent paired differences and should be treated as exploratory under this clustering.
- All methods use the same ROS retained-plan recheck with an SA-SRM uncertainty bubble. Solver guards, slack and retry behavior are not identical to the source publications; this is a comparison of implemented closed-loop systems, not an isolated test of mathematical risk measures.
- Arrival time conditions on arrival and can be selection-biased; a collision may precede a recorded arrival. Safety counts, collisions and timeouts must accompany timing results. Integrated truth risk grows with exposure duration, making timeout comparisons difficult.
- The DR ellipse is a moment-relaxed upper bound and the interior is a surrogate. Stress changes noise and delay together, so individual causes and out-of-distribution performance cannot be separated. No confidence intervals on stress rates are claimed from three runs per method.
- Worker P95 and watchdog RTF describe observed runs, not hard real-time guarantees. Solver success may use a status-zero proxy; consult `slsqp_success_basis` in the trial table. The 85 ms figure is a per-solve online budget and an individual solve can exceed it even when trial P95 does not.
- Figure 4 overlays obstacle truth from each method; red crosses are approximate sampled collision locations and may not coincide exactly with continuous-time evaluator minima. The original pilot was retained in the matched benchmark; the clean timing audit is independent.

Figures: [distributions](figures/fig1_multiseed_distributions.png), [Pareto](figures/fig2_pareto_standard.png), [degradation](figures/fig3_degradation_curve.png), [standard trajectories](figures/fig4_trajectories_standard_4scenes.png), [stress trajectories](figures/fig5_trajectories_stress_3scenes.png). Full precision and trial diagnostics are in the accompanying CSV and JSON files.
