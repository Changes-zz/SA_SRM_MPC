# Round 6: triple ratio and bubble tuning

Each cell is one descriptive trial; no statistical guarantee is implied. See trial_metrics.csv for all per-trial speed, clearance, solver and latency observations. Crossing yaw is measured through the first traversal to y=1.2 m.

| Candidate | Safe gate | Mean crossing yaw ° | Crossing arrival s | Dual nominal s | Worst cylinder gap m | Eligible |
|---|---:|---:|---:|---:|---:|---|
| A1_ratio_base | 3/3 | 78.24311648297102 | 21.42 | 27.73 | 0.4027569327611161 | True |
| A2_ratio_strong_yaw | 2/3 | 179.21243983571887 | 28.384999999999998 | 44.220000000000006 | -0.07630130733444507 | False |
| A3_ratio_s2k | 3/3 | 5.2969919597191115 | 19.205 | 44.67 | 0.3505016872405309 | True |
| B1_bubble_only | 3/3 | 1.833448434620007 | 19.095000000000002 | 33.75 | 0.3208826129912964 | True |
| AB1_synergy_mid | 3/3 | 3.491911400366517 | 18.965000000000003 | 19.78 | 0.3183303296649279 | True |
| AB2_synergy_deep | 3/3 | 39.75499734033469 | 21.32 | 19.380000000000003 | 0.2194043805470569 | False |
| ABC1_full_yaw2 | 2/3 | 3.6051561808881676 | 18.935000000000002 |  | 0.06359333875172901 | False |
| ABC2_full_strong | 3/3 | 3.2003061120656096 | 20.465 | 19.34 | 0.3114648758399855 | True |

Selected for full validation: B1_bubble_only, ABC2_full_strong, AB1_synergy_mid.

| Winner | Safe cells | Crossing yaw ° | Crossing sides / CPA | Dual arrival s | Worst cylinder gap m | Mean worker P95 ms |
|---|---:|---|---|---|---:|---:|
| B1_bubble_only | 8/8 | 0.984926981066724, 2.68196988817329 | rear/rear, rear/rear | 33.75, 32.1 | 0.260 | 43.9 |
| ABC2_full_strong | 8/8 | 3.66477471909041, 2.7358375050408092 | rear/rear, indeterminate/rear | 19.34, 36.45 | 0.300 | 43.6 |
| AB1_synergy_mid | 8/8 | 3.047634169368897, 3.9361886313641365 | rear/rear, rear/rear | 19.78, 20.03 | 0.318 | 40.2 |

Factor comparisons: A3 vs AB1 isolates bubble deflation and the d_safe change; AB1 vs ABC1 isolates the yaw-rate bound. A1/A2/A3 differ in several factors and do not individually isolate the triple ratios. B1 and AB2 also change closing-speed settings, so their results cannot be attributed to bubble size alone.

Speed traces appear in the crossing figure; first deceleration, minimum speed and acceleration jitter are reported in the tables. A low minimum speed or earlier deceleration alone does not establish smoothness. The occlusion audit includes post-goal motion and truth support. See verification.json for completeness, measured real-time factor, holds and tracked-diff comparison.
Bubble and d_safe change: A3_ratio_s2k → AB1_synergy_mid: gate safe 3/3 → 3/3, mean yaw 5.2969919597191115° → 3.491911400366517°, dual nominal 44.67 s → 19.78 s, worst cylinder gap 0.3505016872405309 m → 0.3183303296649279 m.
Yaw-rate bound change: AB1_synergy_mid → ABC1_full_yaw2: gate safe 3/3 → 2/3, mean yaw 3.491911400366517° → 3.6051561808881676°, dual nominal 19.78 s → timeout s, worst cylinder gap 0.3183303296649279 m → 0.06359333875172901 m.
Stronger yaw and goal weights plus automatic scaling: A1_ratio_base → A2_ratio_strong_yaw: gate safe 3/3 → 2/3, mean yaw 78.24311648297102° → 179.21243983571887°, dual nominal 27.73 s → 44.220000000000006 s, worst cylinder gap 0.4027569327611161 m → -0.07630130733444507 m.
B1_bubble_only crossing smoothness indicators: first deceleration y (m) -0.25, unavailable, minimum pre-crossing speed (m/s) 0.00, 0.25, acceleration jitter RMS (m/s³) 2.43, 1.60. Inspect traces for the shape and timing of braking.
ABC2_full_strong crossing smoothness indicators: first deceleration y (m) unavailable, 1.14, minimum pre-crossing speed (m/s) 0.27, 0.00, acceleration jitter RMS (m/s³) 1.54, 1.81. Inspect traces for the shape and timing of braking.
AB1_synergy_mid crossing smoothness indicators: first deceleration y (m) unavailable, unavailable, minimum pre-crossing speed (m/s) 0.27, 0.24, acceleration jitter RMS (m/s³) 2.01, 1.39. Inspect traces for the shape and timing of braking.

These candidates met the numerical 8/8 safety, yaw, pass-side and arrival goals in the observed trials. The braking objective remains unproven: AB1 never dropped below 0.20 m/s in the specified pre-crossing deceleration window, while B1 did so only in the nominal run. The speed traces do not demonstrate consistent early smooth deceleration. AB1 offers the strongest observed speed/clearance trade-off; B1 is an alternative with a slower dual arrival and smaller worst gap.

Candidate for further testing: `B1_bubble_only`.

`export SA_VIEW_MPC_ROOT="/home/changes/Research/SA_SRM_MPC/results/85_triple_ratio_and_bubble_tuning/mpc_roots/B1_bubble_only"`

Candidate for further testing: `AB1_synergy_mid`.

`export SA_VIEW_MPC_ROOT="/home/changes/Research/SA_SRM_MPC/results/85_triple_ratio_and_bubble_tuning/mpc_roots/AB1_synergy_mid"`
