# Publication master: risk measures and SA-SRM component ablation

The five literature risk-measure baselines and three internal variants are compared against **SA_SRM_MPC**. Standard has 20 trials per method, moderate and stress 12 each; the combined headline has 44 per method (264 total). Moderate and stress each use three scenarios and four matched seeds; ablations use the same 12 moderate cells.

Safe arrival requires a confirmed goal and at least 0.02 m cylinder and wall clearance. Collision is a negative gap; a collision may precede arrival or timeout. Arrival time includes only arrivals, including those with collisions. Truth risk is an unnormalized integral over the recorded execution. SLSQP and acceptance are per-trial fractions averaged across trials; worker P95 is a per-trial percentile averaged over trials. Occlusion safety includes its eight-second post-goal hold.

## Grand 264-trial combined headline

| Method | Safe | C / T | Arrival mean ± SD (s) | Worst cylinder (m) | Worst wall (m) | Mean truth risk | SLSQP (%) | Worker P95 mean (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| SA_SRM_MPC | 37/44 | 7 / 2 | 26.76 ± 10.39 | -0.103 | 0.135 | 7.68 | 90.3 | 43.81 |
| Zhu2019_CC_MPC | 37/44 | 7 / 2 | 29.77 ± 17.37 | -0.103 | 0.211 | 7.77 | 92.2 | 39.84 |
| Groot2021_S_MPCC | 30/44 | 11 / 10 | 34.82 ± 11.95 | -0.105 | 0.280 | 10.48 | 54.5 | 69.04 |
| Hakobyan2019_CVaR_MPC | 36/44 | 8 / 0 | 28.70 ± 14.36 | -0.094 | 0.901 | 6.98 | 84.9 | 55.30 |
| Hakobyan2023_DR_MPC | 25/44 | 4 / 17 | 43.56 ± 18.46 | -0.100 | 0.148 | 6.45 | 72.7 | 63.85 |
| Hakobyan2023_DR_MPC_a80 | 36/44 | 6 / 4 | 31.32 ± 12.49 | -0.104 | 0.192 | 8.25 | 87.6 | 52.53 |

## Four-level perception degradation: crossing, dual, mixed

Nominal: n=3; mild (0.01 m / 0.05 s): n=12; moderate (0.025 m / 0.08 s): n=12; stress (0.04 m / 0.12 s): n=12 per method.

| Regime | Method | Safe | C / T | Arrival mean ± SD (s) | Worst cylinder (m) | Worst wall (m) | Mean truth risk | SLSQP (%) | Worker P95 mean (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| nominal_3scene | SA_SRM_MPC | 3/3 | 0 / 0 | 18.99 ± 0.46 | 0.296 | 1.687 | 4.44 | 99.7 | 39.68 |
| nominal_3scene | Zhu2019_CC_MPC | 3/3 | 0 / 0 | 18.98 ± 0.35 | 0.334 | 1.696 | 4.34 | 99.5 | 35.37 |
| nominal_3scene | Groot2021_S_MPCC | 3/3 | 0 / 0 | 28.45 ± 4.98 | 0.357 | 1.227 | 6.17 | 75.2 | 77.63 |
| nominal_3scene | Hakobyan2019_CVaR_MPC | 3/3 | 0 / 0 | 19.47 ± 0.39 | 0.364 | 1.677 | 4.18 | 98.1 | 60.23 |
| nominal_3scene | Hakobyan2023_DR_MPC | 2/3 | 0 / 1 | 38.96 ± 16.55 | 0.225 | 0.203 | 13.63 | 85.6 | 65.49 |
| nominal_3scene | Hakobyan2023_DR_MPC_a80 | 3/3 | 0 / 0 | 21.98 ± 4.99 | 0.408 | 1.649 | 5.01 | 99.1 | 49.94 |
| mild_3scene | SA_SRM_MPC | 12/12 | 0 / 0 | 21.25 ± 3.43 | 0.191 | 1.113 | 5.87 | 99.4 | 42.96 |
| mild_3scene | Zhu2019_CC_MPC | 12/12 | 0 / 0 | 19.41 ± 0.25 | 0.268 | 1.640 | 4.41 | 99.5 | 36.12 |
| mild_3scene | Groot2021_S_MPCC | 9/12 | 2 / 0 | 32.26 ± 8.36 | -0.088 | 0.669 | 7.97 | 70.7 | 77.59 |
| mild_3scene | Hakobyan2019_CVaR_MPC | 12/12 | 0 / 0 | 21.98 ± 4.51 | 0.276 | 1.625 | 5.32 | 98.1 | 60.89 |
| mild_3scene | Hakobyan2023_DR_MPC | 9/12 | 3 / 1 | 45.82 ± 16.14 | -0.100 | 0.196 | 10.28 | 92.8 | 66.31 |
| mild_3scene | Hakobyan2023_DR_MPC_a80 | 12/12 | 0 / 0 | 28.11 ± 11.48 | 0.357 | 0.268 | 7.34 | 98.2 | 55.97 |
| moderate_3scene | SA_SRM_MPC | 12/12 | 0 / 0 | 24.80 ± 4.89 | 0.386 | 1.258 | 6.11 | 99.8 | 46.70 |
| moderate_3scene | Zhu2019_CC_MPC | 12/12 | 0 / 0 | 28.03 ± 15.85 | 0.352 | 0.637 | 6.81 | 99.1 | 42.25 |
| moderate_3scene | Groot2021_S_MPCC | 12/12 | 0 / 0 | 41.88 ± 10.31 | 0.130 | 0.677 | 6.65 | 55.3 | 78.08 |
| moderate_3scene | Hakobyan2019_CVaR_MPC | 12/12 | 0 / 0 | 23.89 ± 3.34 | 0.331 | 1.617 | 5.34 | 96.6 | 67.23 |
| moderate_3scene | Hakobyan2023_DR_MPC | 8/12 | 0 / 4 | 51.44 ± 14.68 | 0.186 | 0.193 | 3.32 | 80.6 | 77.51 |
| moderate_3scene | Hakobyan2023_DR_MPC_a80 | 12/12 | 0 / 0 | 31.20 ± 9.64 | 0.432 | 0.245 | 6.39 | 97.5 | 60.20 |
| stress_3scene | SA_SRM_MPC | 5/12 | 7 / 2 | 41.81 ± 9.97 | -0.103 | 0.135 | 15.08 | 65.6 | 52.08 |
| stress_3scene | Zhu2019_CC_MPC | 5/12 | 7 / 2 | 52.79 ± 15.20 | -0.103 | 0.211 | 16.19 | 72.8 | 50.63 |
| stress_3scene | Groot2021_S_MPCC | 1/12 | 9 / 10 | 52.84 ± 16.01 | -0.105 | 0.280 | 22.27 | 15.5 | 54.03 |
| stress_3scene | Hakobyan2019_CVaR_MPC | 4/12 | 8 / 0 | 46.42 ± 17.15 | -0.094 | 0.901 | 13.90 | 50.4 | 50.24 |
| stress_3scene | Hakobyan2023_DR_MPC | 1/12 | 1 / 11 | 79.08 ± — | -0.096 | 0.148 | 6.63 | 30.1 | 54.71 |
| stress_3scene | Hakobyan2023_DR_MPC_a80 | 4/12 | 6 / 4 | 47.37 ± 7.41 | -0.104 | 0.192 | 15.27 | 59.0 | 53.13 |

## Moderate and stress per scenario

| Regime / scenario | Method | Safe | C / T | Arrival mean ± SD (s) | Worst cylinder (m) | Worst wall (m) | Mean truth risk | SLSQP (%) | Worker P95 mean (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| moderate_3scene / crossing | SA_SRM_MPC | 4/4 | 0 / 0 | 21.34 ± 0.37 | 0.397 | 1.697 | 3.63 | 99.6 | 42.87 |
| moderate_3scene / crossing | Zhu2019_CC_MPC | 4/4 | 0 / 0 | 20.83 ± 0.21 | 0.385 | 1.694 | 3.58 | 99.5 | 37.54 |
| moderate_3scene / crossing | Groot2021_S_MPCC | 4/4 | 0 / 0 | 38.12 ± 17.60 | 0.565 | 1.258 | 4.58 | 80.2 | 77.55 |
| moderate_3scene / crossing | Hakobyan2019_CVaR_MPC | 4/4 | 0 / 0 | 21.73 ± 0.52 | 0.331 | 1.617 | 3.45 | 98.3 | 61.08 |
| moderate_3scene / crossing | Hakobyan2023_DR_MPC | 3/4 | 0 / 1 | 54.00 ± 5.20 | 0.186 | 0.193 | 5.69 | 74.8 | 77.79 |
| moderate_3scene / crossing | Hakobyan2023_DR_MPC_a80 | 4/4 | 0 / 0 | 22.12 ± 0.41 | 0.481 | 1.652 | 2.81 | 99.5 | 50.86 |
| moderate_3scene / dual | SA_SRM_MPC | 4/4 | 0 / 0 | 30.21 ± 5.00 | 0.386 | 1.258 | 9.92 | 99.8 | 47.94 |
| moderate_3scene / dual | Zhu2019_CC_MPC | 4/4 | 0 / 0 | 39.85 ± 25.13 | 0.363 | 0.637 | 11.25 | 99.4 | 39.87 |
| moderate_3scene / dual | Groot2021_S_MPCC | 4/4 | 0 / 0 | 43.24 ± 6.75 | 0.218 | 0.677 | 7.09 | 41.1 | 78.37 |
| moderate_3scene / dual | Hakobyan2019_CVaR_MPC | 4/4 | 0 / 0 | 28.33 ± 0.96 | 0.439 | 1.687 | 8.08 | 96.9 | 68.22 |
| moderate_3scene / dual | Hakobyan2023_DR_MPC | 1/4 | 0 / 3 | 82.92 ± — | 0.514 | 0.194 | 3.37 | 78.0 | 77.55 |
| moderate_3scene / dual | Hakobyan2023_DR_MPC_a80 | 4/4 | 0 / 0 | 42.52 ± 6.74 | 0.531 | 0.245 | 8.83 | 95.5 | 65.41 |
| moderate_3scene / mixed | SA_SRM_MPC | 4/4 | 0 / 0 | 22.87 ± 1.56 | 0.387 | 1.689 | 4.80 | 99.8 | 49.30 |
| moderate_3scene / mixed | Zhu2019_CC_MPC | 4/4 | 0 / 0 | 23.43 ± 2.42 | 0.352 | 1.315 | 5.59 | 98.3 | 49.34 |
| moderate_3scene / mixed | Groot2021_S_MPCC | 4/4 | 0 / 0 | 44.28 ± 2.27 | 0.130 | 1.038 | 8.27 | 44.7 | 78.31 |
| moderate_3scene / mixed | Hakobyan2019_CVaR_MPC | 4/4 | 0 / 0 | 21.60 ± 0.42 | 0.357 | 1.681 | 4.49 | 94.7 | 72.39 |
| moderate_3scene / mixed | Hakobyan2023_DR_MPC | 4/4 | 0 / 0 | 41.65 ± 4.48 | 0.999 | 0.463 | 0.91 | 89.0 | 77.20 |
| moderate_3scene / mixed | Hakobyan2023_DR_MPC_a80 | 4/4 | 0 / 0 | 28.97 ± 2.74 | 0.432 | 1.344 | 7.52 | 97.5 | 64.33 |
| stress_3scene / crossing | SA_SRM_MPC | 2/4 | 2 / 0 | 35.74 ± 10.10 | -0.087 | 1.445 | 8.62 | 78.7 | 49.47 |
| stress_3scene / crossing | Zhu2019_CC_MPC | 1/4 | 3 / 0 | 50.18 ± 9.70 | -0.102 | 0.838 | 15.91 | 75.1 | 50.78 |
| stress_3scene / crossing | Groot2021_S_MPCC | 1/4 | 3 / 2 | 52.84 ± 16.01 | -0.104 | 0.528 | 21.64 | 33.7 | 53.23 |
| stress_3scene / crossing | Hakobyan2019_CVaR_MPC | 1/4 | 3 / 0 | 38.23 ± 6.30 | -0.091 | 1.515 | 9.37 | 54.2 | 49.80 |
| stress_3scene / crossing | Hakobyan2023_DR_MPC | 1/4 | 0 / 3 | 79.08 ± — | 0.023 | 0.201 | 5.40 | 47.0 | 57.87 |
| stress_3scene / crossing | Hakobyan2023_DR_MPC_a80 | 1/4 | 3 / 0 | 48.98 ± 6.59 | -0.104 | 0.503 | 11.93 | 65.7 | 51.50 |
| stress_3scene / dual | SA_SRM_MPC | 1/4 | 3 / 1 | 47.97 ± 3.92 | -0.082 | 0.202 | 21.51 | 64.0 | 52.89 |
| stress_3scene / dual | Zhu2019_CC_MPC | 0/4 | 4 / 2 | 77.01 ± 10.39 | -0.103 | 0.792 | 29.72 | 63.7 | 51.95 |
| stress_3scene / dual | Groot2021_S_MPCC | 0/4 | 4 / 4 | — ± — | -0.105 | 0.280 | 29.25 | 9.6 | 54.52 |
| stress_3scene / dual | Hakobyan2019_CVaR_MPC | 1/4 | 3 / 0 | 66.71 ± 12.73 | -0.094 | 0.901 | 23.11 | 43.6 | 51.49 |
| stress_3scene / dual | Hakobyan2023_DR_MPC | 0/4 | 1 / 4 | — ± — | -0.096 | 0.148 | 11.89 | 25.8 | 52.36 |
| stress_3scene / dual | Hakobyan2023_DR_MPC_a80 | 0/4 | 3 / 3 | 58.68 ± — | -0.086 | 0.829 | 26.75 | 58.2 | 55.30 |
| stress_3scene / mixed | SA_SRM_MPC | 2/4 | 2 / 1 | 43.75 ± 11.97 | -0.103 | 0.135 | 15.12 | 54.1 | 53.88 |
| stress_3scene / mixed | Zhu2019_CC_MPC | 4/4 | 0 / 0 | 43.29 ± 6.54 | 0.266 | 0.211 | 2.93 | 79.6 | 49.17 |
| stress_3scene / mixed | Groot2021_S_MPCC | 0/4 | 2 / 4 | — ± — | -0.086 | 0.698 | 15.93 | 3.2 | 54.33 |
| stress_3scene / mixed | Hakobyan2019_CVaR_MPC | 2/4 | 2 / 0 | 34.34 ± 6.61 | -0.071 | 1.216 | 9.22 | 53.5 | 49.44 |
| stress_3scene / mixed | Hakobyan2023_DR_MPC | 0/4 | 0 / 4 | — ± — | 0.304 | 0.188 | 2.59 | 17.5 | 53.91 |
| stress_3scene / mixed | Hakobyan2023_DR_MPC_a80 | 3/4 | 0 / 1 | 41.46 ± 2.42 | 0.096 | 0.192 | 7.15 | 53.0 | 52.59 |

## Paired Wilcoxon signed-rank tests and Holm adjustment

Two-sided signed-rank tests compare SA-SRM minus baseline on matched scenario, condition and seed. Holm–Bonferroni adjusts the five baseline tests separately within each regime and metric; families across metrics and regimes are not jointly corrected. Arrival pairs require both trials to have arrived; no timeout is imputed. The actual pair count is shown. SciPy uses its default zero handling and method selection, including a normal approximation when ties preclude an exact calculation.

| Regime | Metric | Baseline | Matched | Used | Median SA − baseline | Raw p | Holm p |
|---|---|---|---:|---:|---:|---:|---:|
| standard_4scene | arrival_s | Zhu2019_CC_MPC | 20 | 20 | 0.2350 | 0.21617 | 0.43233 |
| standard_4scene | arrival_s | Groot2021_S_MPCC | 20 | 20 | -7.2100 | 0.00000 | 0.00001 |
| standard_4scene | arrival_s | Hakobyan2019_CVaR_MPC | 20 | 20 | -0.3900 | 0.24549 | 0.43233 |
| standard_4scene | arrival_s | Hakobyan2023_DR_MPC | 20 | 18 | -12.9450 | 0.00001 | 0.00003 |
| standard_4scene | arrival_s | Hakobyan2023_DR_MPC_a80 | 20 | 20 | -0.4800 | 0.01362 | 0.04085 |
| standard_4scene | worst_cylinder_gap_m | Zhu2019_CC_MPC | 20 | 20 | -0.0058 | 0.32998 | 0.98995 |
| standard_4scene | worst_cylinder_gap_m | Groot2021_S_MPCC | 20 | 20 | -0.1267 | 0.45238 | 0.98995 |
| standard_4scene | worst_cylinder_gap_m | Hakobyan2019_CVaR_MPC | 20 | 20 | -0.0227 | 0.00831 | 0.03323 |
| standard_4scene | worst_cylinder_gap_m | Hakobyan2023_DR_MPC | 20 | 20 | -0.0110 | 0.78413 | 0.98995 |
| standard_4scene | worst_cylinder_gap_m | Hakobyan2023_DR_MPC_a80 | 20 | 20 | -0.0812 | 0.00026 | 0.00131 |
| standard_4scene | worst_wall_gap_m | Zhu2019_CC_MPC | 20 | 20 | 0.0016 | 0.49801 | 0.49801 |
| standard_4scene | worst_wall_gap_m | Groot2021_S_MPCC | 20 | 20 | 0.4232 | 0.00002 | 0.00008 |
| standard_4scene | worst_wall_gap_m | Hakobyan2019_CVaR_MPC | 20 | 20 | 0.0042 | 0.17685 | 0.35371 |
| standard_4scene | worst_wall_gap_m | Hakobyan2023_DR_MPC | 20 | 20 | 0.7786 | 0.00000 | 0.00001 |
| standard_4scene | worst_wall_gap_m | Hakobyan2023_DR_MPC_a80 | 20 | 20 | 0.0204 | 0.00730 | 0.02189 |
| standard_4scene | posthoc_risk_integral | Zhu2019_CC_MPC | 20 | 20 | 0.0240 | 0.02958 | 0.11830 |
| standard_4scene | posthoc_risk_integral | Groot2021_S_MPCC | 20 | 20 | -0.4101 | 0.00639 | 0.03195 |
| standard_4scene | posthoc_risk_integral | Hakobyan2019_CVaR_MPC | 20 | 20 | 0.1486 | 0.08255 | 0.24765 |
| standard_4scene | posthoc_risk_integral | Hakobyan2023_DR_MPC | 20 | 20 | -0.8824 | 0.08969 | 0.24765 |
| standard_4scene | posthoc_risk_integral | Hakobyan2023_DR_MPC_a80 | 20 | 20 | 0.0022 | 0.78413 | 0.78413 |
| standard_4scene | slsqp_success_rate | Zhu2019_CC_MPC | 20 | 20 | 0.0000 | 0.86460 | 0.86460 |
| standard_4scene | slsqp_success_rate | Groot2021_S_MPCC | 20 | 20 | 0.1317 | 0.00000 | 0.00001 |
| standard_4scene | slsqp_success_rate | Hakobyan2019_CVaR_MPC | 20 | 20 | 0.0102 | 0.00378 | 0.01135 |
| standard_4scene | slsqp_success_rate | Hakobyan2023_DR_MPC | 20 | 20 | 0.0119 | 0.00123 | 0.00490 |
| standard_4scene | slsqp_success_rate | Hakobyan2023_DR_MPC_a80 | 20 | 20 | 0.0000 | 0.05347 | 0.10695 |
| standard_4scene | worker_p95_ms | Zhu2019_CC_MPC | 20 | 20 | 4.8352 | 0.00003 | 0.00006 |
| standard_4scene | worker_p95_ms | Groot2021_S_MPCC | 20 | 20 | -35.9323 | 0.00000 | 0.00001 |
| standard_4scene | worker_p95_ms | Hakobyan2019_CVaR_MPC | 20 | 20 | -16.8834 | 0.00005 | 0.00006 |
| standard_4scene | worker_p95_ms | Hakobyan2023_DR_MPC | 20 | 20 | -23.2364 | 0.00000 | 0.00001 |
| standard_4scene | worker_p95_ms | Hakobyan2023_DR_MPC_a80 | 20 | 20 | -8.1138 | 0.00002 | 0.00006 |
| moderate_3scene | arrival_s | Zhu2019_CC_MPC | 12 | 12 | 0.4750 | 0.62207 | 0.84766 |
| moderate_3scene | arrival_s | Groot2021_S_MPCC | 12 | 12 | -18.3150 | 0.00146 | 0.00732 |
| moderate_3scene | arrival_s | Hakobyan2019_CVaR_MPC | 12 | 12 | 0.0700 | 0.42383 | 0.84766 |
| moderate_3scene | arrival_s | Hakobyan2023_DR_MPC | 12 | 8 | -27.1150 | 0.00781 | 0.02734 |
| moderate_3scene | arrival_s | Hakobyan2023_DR_MPC_a80 | 12 | 12 | -4.2700 | 0.00684 | 0.02734 |
| moderate_3scene | worst_cylinder_gap_m | Zhu2019_CC_MPC | 12 | 12 | 0.0198 | 0.33936 | 0.61084 |
| moderate_3scene | worst_cylinder_gap_m | Groot2021_S_MPCC | 12 | 12 | -0.1479 | 0.23340 | 0.61084 |
| moderate_3scene | worst_cylinder_gap_m | Hakobyan2019_CVaR_MPC | 12 | 12 | -0.0312 | 0.20361 | 0.61084 |
| moderate_3scene | worst_cylinder_gap_m | Hakobyan2023_DR_MPC | 12 | 12 | -0.5129 | 0.01221 | 0.04883 |
| moderate_3scene | worst_cylinder_gap_m | Hakobyan2023_DR_MPC_a80 | 12 | 12 | -0.1072 | 0.00146 | 0.00732 |
| moderate_3scene | worst_wall_gap_m | Zhu2019_CC_MPC | 12 | 12 | 0.0012 | 0.42383 | 0.53223 |
| moderate_3scene | worst_wall_gap_m | Groot2021_S_MPCC | 12 | 12 | 0.3996 | 0.00488 | 0.01953 |
| moderate_3scene | worst_wall_gap_m | Hakobyan2019_CVaR_MPC | 12 | 12 | 0.0051 | 0.26611 | 0.53223 |
| moderate_3scene | worst_wall_gap_m | Hakobyan2023_DR_MPC | 12 | 12 | 1.3474 | 0.00049 | 0.00244 |
| moderate_3scene | worst_wall_gap_m | Hakobyan2023_DR_MPC_a80 | 12 | 12 | 0.2158 | 0.00928 | 0.02783 |
| moderate_3scene | posthoc_risk_integral | Zhu2019_CC_MPC | 12 | 12 | 0.0016 | 1.00000 | 1.00000 |
| moderate_3scene | posthoc_risk_integral | Groot2021_S_MPCC | 12 | 12 | -0.8762 | 0.46973 | 1.00000 |
| moderate_3scene | posthoc_risk_integral | Hakobyan2019_CVaR_MPC | 12 | 12 | 0.3077 | 0.03418 | 0.17090 |
| moderate_3scene | posthoc_risk_integral | Hakobyan2023_DR_MPC | 12 | 12 | 3.8382 | 0.04248 | 0.17090 |
| moderate_3scene | posthoc_risk_integral | Hakobyan2023_DR_MPC_a80 | 12 | 12 | 0.1009 | 0.67725 | 1.00000 |
| moderate_3scene | slsqp_success_rate | Zhu2019_CC_MPC | 12 | 12 | 0.0022 | 0.00993 | 0.01367 |
| moderate_3scene | slsqp_success_rate | Groot2021_S_MPCC | 12 | 12 | 0.5404 | 0.00049 | 0.00244 |
| moderate_3scene | slsqp_success_rate | Hakobyan2019_CVaR_MPC | 12 | 12 | 0.0286 | 0.00049 | 0.00244 |
| moderate_3scene | slsqp_success_rate | Hakobyan2023_DR_MPC | 12 | 12 | 0.1298 | 0.00049 | 0.00244 |
| moderate_3scene | slsqp_success_rate | Hakobyan2023_DR_MPC_a80 | 12 | 12 | 0.0084 | 0.00684 | 0.01367 |
| moderate_3scene | worker_p95_ms | Zhu2019_CC_MPC | 12 | 12 | 6.5821 | 0.04248 | 0.04248 |
| moderate_3scene | worker_p95_ms | Groot2021_S_MPCC | 12 | 12 | -31.4357 | 0.00049 | 0.00244 |
| moderate_3scene | worker_p95_ms | Hakobyan2019_CVaR_MPC | 12 | 12 | -20.8522 | 0.00049 | 0.00244 |
| moderate_3scene | worker_p95_ms | Hakobyan2023_DR_MPC | 12 | 12 | -30.3968 | 0.00049 | 0.00244 |
| moderate_3scene | worker_p95_ms | Hakobyan2023_DR_MPC_a80 | 12 | 12 | -11.3470 | 0.00049 | 0.00244 |
| stress_3scene | arrival_s | Zhu2019_CC_MPC | 12 | 9 | -7.6700 | 0.01953 | 0.09766 |
| stress_3scene | arrival_s | Groot2021_S_MPCC | 12 | 2 | -16.9000 | 0.50000 | 1.00000 |
| stress_3scene | arrival_s | Hakobyan2019_CVaR_MPC | 12 | 10 | -0.8550 | 0.55664 | 1.00000 |
| stress_3scene | arrival_s | Hakobyan2023_DR_MPC | 12 | 1 | -39.8500 | 1.00000 | 1.00000 |
| stress_3scene | arrival_s | Hakobyan2023_DR_MPC_a80 | 12 | 7 | -10.9700 | 0.29688 | 1.00000 |
| stress_3scene | worst_cylinder_gap_m | Zhu2019_CC_MPC | 12 | 12 | 0.0343 | 0.96973 | 1.00000 |
| stress_3scene | worst_cylinder_gap_m | Groot2021_S_MPCC | 12 | 12 | 0.0295 | 0.33936 | 1.00000 |
| stress_3scene | worst_cylinder_gap_m | Hakobyan2019_CVaR_MPC | 12 | 12 | 0.0065 | 0.90967 | 1.00000 |
| stress_3scene | worst_cylinder_gap_m | Hakobyan2023_DR_MPC | 12 | 12 | -0.3859 | 0.00928 | 0.04639 |
| stress_3scene | worst_cylinder_gap_m | Hakobyan2023_DR_MPC_a80 | 12 | 12 | -0.0008 | 0.90967 | 1.00000 |
| stress_3scene | worst_wall_gap_m | Zhu2019_CC_MPC | 12 | 12 | 0.4207 | 0.07715 | 0.30859 |
| stress_3scene | worst_wall_gap_m | Groot2021_S_MPCC | 12 | 12 | 0.2629 | 0.26611 | 0.53223 |
| stress_3scene | worst_wall_gap_m | Hakobyan2019_CVaR_MPC | 12 | 12 | -0.1129 | 0.15137 | 0.45410 |
| stress_3scene | worst_wall_gap_m | Hakobyan2023_DR_MPC | 12 | 12 | 1.1180 | 0.00146 | 0.00732 |
| stress_3scene | worst_wall_gap_m | Hakobyan2023_DR_MPC_a80 | 12 | 12 | 0.1000 | 0.67725 | 0.67725 |
| stress_3scene | posthoc_risk_integral | Zhu2019_CC_MPC | 12 | 12 | -1.6261 | 0.62207 | 1.00000 |
| stress_3scene | posthoc_risk_integral | Groot2021_S_MPCC | 12 | 12 | -3.2606 | 0.10986 | 0.43945 |
| stress_3scene | posthoc_risk_integral | Hakobyan2019_CVaR_MPC | 12 | 12 | 0.7253 | 0.85010 | 1.00000 |
| stress_3scene | posthoc_risk_integral | Hakobyan2023_DR_MPC | 12 | 12 | 5.6042 | 0.01611 | 0.08057 |
| stress_3scene | posthoc_risk_integral | Hakobyan2023_DR_MPC_a80 | 12 | 12 | 1.7960 | 1.00000 | 1.00000 |
| stress_3scene | slsqp_success_rate | Zhu2019_CC_MPC | 12 | 12 | -0.0257 | 0.42383 | 0.60254 |
| stress_3scene | slsqp_success_rate | Groot2021_S_MPCC | 12 | 12 | 0.4717 | 0.00049 | 0.00244 |
| stress_3scene | slsqp_success_rate | Hakobyan2019_CVaR_MPC | 12 | 12 | 0.1927 | 0.01611 | 0.04834 |
| stress_3scene | slsqp_success_rate | Hakobyan2023_DR_MPC | 12 | 12 | 0.3883 | 0.00098 | 0.00391 |
| stress_3scene | slsqp_success_rate | Hakobyan2023_DR_MPC_a80 | 12 | 12 | 0.0989 | 0.30127 | 0.60254 |
| stress_3scene | worker_p95_ms | Zhu2019_CC_MPC | 12 | 12 | 0.9656 | 0.33936 | 1.00000 |
| stress_3scene | worker_p95_ms | Groot2021_S_MPCC | 12 | 12 | -2.0237 | 0.30127 | 1.00000 |
| stress_3scene | worker_p95_ms | Hakobyan2019_CVaR_MPC | 12 | 12 | 1.0216 | 0.42383 | 1.00000 |
| stress_3scene | worker_p95_ms | Hakobyan2023_DR_MPC | 12 | 12 | -1.8514 | 0.20361 | 1.00000 |
| stress_3scene | worker_p95_ms | Hakobyan2023_DR_MPC_a80 | 12 | 12 | -0.5360 | 0.67725 | 1.00000 |
| degraded_mod_stress_24 | arrival_s | Zhu2019_CC_MPC | 24 | 21 | -0.4400 | 0.12808 | 0.25616 |
| degraded_mod_stress_24 | arrival_s | Groot2021_S_MPCC | 24 | 14 | -17.0600 | 0.00037 | 0.00183 |
| degraded_mod_stress_24 | arrival_s | Hakobyan2019_CVaR_MPC | 24 | 22 | 0.0700 | 0.89874 | 0.89874 |
| degraded_mod_stress_24 | arrival_s | Hakobyan2023_DR_MPC | 24 | 9 | -27.3200 | 0.00391 | 0.01562 |
| degraded_mod_stress_24 | arrival_s | Hakobyan2023_DR_MPC_a80 | 24 | 19 | -7.8200 | 0.00618 | 0.01854 |
| degraded_mod_stress_24 | worst_cylinder_gap_m | Zhu2019_CC_MPC | 24 | 24 | 0.0267 | 0.42234 | 1.00000 |
| degraded_mod_stress_24 | worst_cylinder_gap_m | Groot2021_S_MPCC | 24 | 24 | -0.0227 | 0.70476 | 1.00000 |
| degraded_mod_stress_24 | worst_cylinder_gap_m | Hakobyan2019_CVaR_MPC | 24 | 24 | -0.0173 | 0.40611 | 1.00000 |
| degraded_mod_stress_24 | worst_cylinder_gap_m | Hakobyan2023_DR_MPC | 24 | 24 | -0.4403 | 0.00015 | 0.00075 |
| degraded_mod_stress_24 | worst_cylinder_gap_m | Hakobyan2023_DR_MPC_a80 | 24 | 24 | -0.0977 | 0.09510 | 0.38038 |
| degraded_mod_stress_24 | worst_wall_gap_m | Zhu2019_CC_MPC | 24 | 24 | 0.0122 | 0.07379 | 0.14759 |
| degraded_mod_stress_24 | worst_wall_gap_m | Groot2021_S_MPCC | 24 | 24 | 0.3915 | 0.00652 | 0.02606 |
| degraded_mod_stress_24 | worst_wall_gap_m | Hakobyan2019_CVaR_MPC | 24 | 24 | 0.0030 | 0.50877 | 0.50877 |
| degraded_mod_stress_24 | worst_wall_gap_m | Hakobyan2023_DR_MPC | 24 | 24 | 1.1763 | 0.00000 | 0.00000 |
| degraded_mod_stress_24 | worst_wall_gap_m | Hakobyan2023_DR_MPC_a80 | 24 | 24 | 0.1702 | 0.03948 | 0.11844 |
| degraded_mod_stress_24 | posthoc_risk_integral | Zhu2019_CC_MPC | 24 | 24 | 0.0016 | 0.68399 | 1.00000 |
| degraded_mod_stress_24 | posthoc_risk_integral | Groot2021_S_MPCC | 24 | 24 | -2.3585 | 0.07873 | 0.31492 |
| degraded_mod_stress_24 | posthoc_risk_integral | Hakobyan2019_CVaR_MPC | 24 | 24 | 0.3592 | 0.24053 | 0.72160 |
| degraded_mod_stress_24 | posthoc_risk_integral | Hakobyan2023_DR_MPC | 24 | 24 | 3.8382 | 0.00074 | 0.00371 |
| degraded_mod_stress_24 | posthoc_risk_integral | Hakobyan2023_DR_MPC_a80 | 24 | 24 | 0.6722 | 0.94411 | 1.00000 |
| degraded_mod_stress_24 | slsqp_success_rate | Zhu2019_CC_MPC | 24 | 24 | 0.0004 | 0.78429 | 0.78429 |
| degraded_mod_stress_24 | slsqp_success_rate | Groot2021_S_MPCC | 24 | 24 | 0.5114 | 0.00000 | 0.00000 |
| degraded_mod_stress_24 | slsqp_success_rate | Hakobyan2019_CVaR_MPC | 24 | 24 | 0.0460 | 0.00043 | 0.00129 |
| degraded_mod_stress_24 | slsqp_success_rate | Hakobyan2023_DR_MPC | 24 | 24 | 0.2189 | 0.00000 | 0.00000 |
| degraded_mod_stress_24 | slsqp_success_rate | Hakobyan2023_DR_MPC_a80 | 24 | 24 | 0.0288 | 0.01641 | 0.03281 |
| degraded_mod_stress_24 | worker_p95_ms | Zhu2019_CC_MPC | 24 | 24 | 4.5106 | 0.01641 | 0.01641 |
| degraded_mod_stress_24 | worker_p95_ms | Groot2021_S_MPCC | 24 | 24 | -18.2368 | 0.00011 | 0.00043 |
| degraded_mod_stress_24 | worker_p95_ms | Hakobyan2019_CVaR_MPC | 24 | 24 | -10.2826 | 0.00314 | 0.00629 |
| degraded_mod_stress_24 | worker_p95_ms | Hakobyan2023_DR_MPC | 24 | 24 | -19.0470 | 0.00006 | 0.00032 |
| degraded_mod_stress_24 | worker_p95_ms | Hakobyan2023_DR_MPC_a80 | 24 | 24 | -6.4572 | 0.00096 | 0.00289 |

## Internal SA-SRM component ablation, moderate (n=12)

| Method | Safe | C / T | Arrival mean ± SD (s) | Worst cylinder (m) | Worst wall (m) | Mean truth risk | SLSQP (%) | Worker P95 mean (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| SA_SRM_MPC | 12/12 | 0 / 0 | 24.80 ± 4.89 | 0.386 | 1.258 | 6.11 | 99.8 | 46.70 |
| SRM_Fixed_Low | 12/12 | 0 / 0 | 25.09 ± 4.82 | 0.367 | 1.217 | 6.20 | 99.7 | 48.67 |
| SRM_Fixed_High | 11/12 | 1 / 0 | 27.13 ± 10.30 | -0.094 | 0.405 | 7.77 | 97.2 | 50.85 |
| SA_SRM_NoClosing | 12/12 | 0 / 0 | 25.20 ± 4.34 | 0.272 | 0.806 | 6.61 | 99.7 | 49.27 |

Fixed-low uses θ=0, fixed-high θ=5, and NoClosing sets κ=0. Paired two-sided Wilcoxon tests compare SA-SRM with each variant; Holm is applied across three variants per metric.

| Metric | Variant | Matched | Used | Median SA − variant | Raw p | Holm p |
|---|---|---:|---:|---:|---:|---:|
| arrival_s | SRM_Fixed_Low | 12 | 12 | 0.0700 | 1.00000 | 1.00000 |
| arrival_s | SRM_Fixed_High | 12 | 12 | -0.2750 | 0.85010 | 1.00000 |
| arrival_s | SA_SRM_NoClosing | 12 | 12 | -0.7850 | 0.73340 | 1.00000 |
| worst_cylinder_gap_m | SRM_Fixed_Low | 12 | 12 | -0.0006 | 0.96973 | 1.00000 |
| worst_cylinder_gap_m | SRM_Fixed_High | 12 | 12 | 0.0344 | 0.06396 | 0.19189 |
| worst_cylinder_gap_m | SA_SRM_NoClosing | 12 | 12 | -0.0015 | 0.62207 | 1.00000 |
| worst_wall_gap_m | SRM_Fixed_Low | 12 | 12 | 0.0001 | 0.51855 | 0.93945 |
| worst_wall_gap_m | SRM_Fixed_High | 12 | 12 | 0.0011 | 0.17627 | 0.52881 |
| worst_wall_gap_m | SA_SRM_NoClosing | 12 | 12 | 0.0014 | 0.46973 | 0.93945 |
| posthoc_risk_integral | SRM_Fixed_Low | 12 | 12 | -0.0395 | 0.62207 | 0.93945 |
| posthoc_risk_integral | SRM_Fixed_High | 12 | 12 | -0.1042 | 0.17627 | 0.52881 |
| posthoc_risk_integral | SA_SRM_NoClosing | 12 | 12 | -0.0939 | 0.46973 | 0.93945 |
| slsqp_success_rate | SRM_Fixed_Low | 12 | 12 | 0.0001 | 0.13941 | 0.27883 |
| slsqp_success_rate | SRM_Fixed_High | 12 | 12 | 0.0040 | 0.00928 | 0.02783 |
| slsqp_success_rate | SA_SRM_NoClosing | 12 | 12 | 0.0002 | 0.47691 | 0.47691 |
| worker_p95_ms | SRM_Fixed_Low | 12 | 12 | -0.9017 | 0.04248 | 0.12744 |
| worker_p95_ms | SRM_Fixed_High | 12 | 12 | -1.2657 | 0.09229 | 0.12793 |
| worker_p95_ms | SA_SRM_NoClosing | 12 | 12 | -1.6885 | 0.06396 | 0.12793 |

## Solver vulnerability and before/after verification

The whole-horizon reserve could be unreachable while braking placed the robot in the path of an oncoming obstacle. The fix admits a guarded active escape when braking violates the minimum gap and the escape improves clearance; the separate infeasible-seed fix retains a guarded budget iterate. The following pairs compare the 12 moderate SA-SRM runs before and after the solver fix.

| Scenario / seed | Safe before → after | Cylinder gap before → after (m) | SLSQP before → after (%) |
|---|---:|---:|---:|
| crossing / 6401 | True → True | 0.421 → 0.427 | 100.0 → 99.5 |
| crossing / 6402 | True → True | 0.377 → 0.424 | 99.5 → 99.5 |
| crossing / 6403 | True → True | 0.406 → 0.397 | 98.6 → 100.0 |
| crossing / 6404 | True → True | 0.421 → 0.416 | 99.5 → 99.5 |
| dual / 6501 | False → True | -0.044 → 0.386 | 84.6 → 100.0 |
| dual / 6502 | True → True | 0.406 → 0.417 | 99.3 → 99.6 |
| dual / 6503 | True → True | 0.296 → 0.398 | 99.3 → 100.0 |
| dual / 6504 | True → True | 0.420 → 0.413 | 99.6 → 99.7 |
| mixed / 6601 | True → True | 0.383 → 0.413 | 99.6 → 99.6 |
| mixed / 6602 | True → True | 0.361 → 0.497 | 99.5 → 100.0 |
| mixed / 6603 | True → True | 0.435 → 0.387 | 98.8 → 99.6 |
| mixed / 6604 | True → True | 0.389 → 0.395 | 99.1 → 100.0 |

Safe arrivals: **11/12 → 12/12**. The independent solver regression tests exercise both fixes. The retained-plan `recheck_remaining_plan` was decoupled from the baseline risk measure; the moderate baseline, fixed SA-SRM, stress, and ablation runs use the unified fixed and decoupled codebase. This is a code provenance statement, not a randomized isolation of recheck effects.

## Truth support and timeout shutdown edges

All 324 table entries (264 main + 48 ablation + 12 pre-fix; the 12 full moderate trials appear in both the main and ablation tables) satisfy the requested master support policy. All arrived trials retain the canonical complete-trajectory requirement. For timed-out trials only, the master accepts incomplete trajectory flags when source-stamped truth, sufficient robot samples, complete truth and risk, wall geometry, both grid coverages of 1.0, and an empty error list are present. The recorded interval remains shorter than the requested timeout; this does not establish safety in the unrecorded tail. These four records (4/324 entries) use that exception:

- `92_moderate_degradation_72/Hakobyan2023_DR_MPC_dual_moderate_6503`: outcome timed_out; canonical trajectory_complete=false; master timeout exception=true.
- `92_moderate_degradation_72/Hakobyan2023_DR_MPC_dual_moderate_6504`: outcome timed_out; canonical trajectory_complete=false; master timeout exception=true.
- `93_stress_multiseed_72/Hakobyan2023_DR_MPC_crossing_stress_5402`: outcome timed_out; canonical trajectory_complete=false; master timeout exception=true.
- `93_stress_multiseed_72/Zhu2019_CC_MPC_dual_stress_5503`: outcome timed_out; canonical trajectory_complete=false; master timeout exception=true.

The trial CSV retains `trajectory_complete`, `canonical_truth_supported`, and `timeout_shutdown_edge`; for these timeouts, collision and near-miss reflect only the recorded supported interval, and safe arrival remains false.

## Methodological boundaries

- Standard 89/90/91 preceded the solver and recheck fixes; moderate, stress, and ablation used the unified fixed and decoupled codebase. Comparisons across these regimes therefore also cross code revisions.
- At 0.04 m scan noise, LiDAR static-cluster fragmentation affects all six controllers. Noise and delay change together, so their separate effects are not identified.
- Repeated seeds within a scenario are clustered; paired Wilcoxon tests are exploratory and do not establish generalization across scenarios. Conditional arrival times are subject to selection and exclude timeouts. The parametrized `test_recheck_uses_method_specific_directional_margin` verifies each baseline recheck margin and verifies that changing the SA-SRM delta does not alter a baseline margin.
- SLSQP convergence and worker P95 summarize observed trials and do not establish hard real-time guarantees. Trial risk integrals are duration-dependent. In the stress outcome chart, “arrived, unsafe” includes one near-miss arrival without a collision; timeout counts can also contain a collision.
- The mechanistic plot shows the maximum predicted covariance uncertainty and corresponding maximum logged θ across obstacle/horizon cells. Clearance is interpolated cylinder truth on recorded odometry samples; the 0.65 m line is the configured risk distance, not a collision boundary.

Full-precision trial, summary and paired-statistic CSV/JSON tables and the five figures accompany this report.
