# Round 1 — crossing OFAT study

This is one run per parameter point, not a statistical comparison. Recovery attempts followed infrastructure-only launch failures; original attempts and their logs are retained. Goals, geometry, obstacle motion, model horizon and sampling were fixed. HUD changes were pre-existing and preserved.

| Trial | Outcome | Safe | Cross / CPA | Circle gap (m) | Wall gap (m) | Arrival (s) | Low speed (s) | Solver success | P95 (ms) | Active RTF |
|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| base_nominal_launch_recovery | goal_reached | True | indeterminate / rear | 0.404 | 1.335 | 24.28 | 1.68 | 0.979 | 56.1 | 1.000 |
| base_impaired_launch_recovery | goal_reached | True | rear / rear | 0.463 | 1.509 | 22.05 | 1.85 | 1.000 | 47.2 | 1.000 |
| goal_0p1_launch_recovery | goal_reached | True | rear / front | 0.323 | 0.281 | 41.73 | 1.61 | 0.930 | 61.1 | 1.000 |
| goal_0p3_launch_recovery | goal_reached | True | rear / front | 0.052 | 0.261 | 38.77 | 4.07 | 0.884 | 77.7 | 1.000 |
| goal_3p0_launch_recovery | goal_reached | True | rear / rear | 0.432 | 1.510 | 21.54 | 1.76 | 1.000 | 47.6 | 1.000 |
| goal_10p0_launch_recovery | goal_reached | True | rear / rear | 0.458 | 1.686 | 18.97 | 0.11 | 0.995 | 53.8 | 0.999 |
| ctrl_10x_launch_recovery | goal_reached | False | front / front | -0.101 | 0.893 | 64.27 | 7.17 | 0.679 | 78.2 | 1.000 |
| ctrl_50x_launch_recovery | timed_out | False | front / front | 0.278 | 0.941 | — | 53.50 | 0.963 | 59.8 | 1.000 |
| ctrl_200x_launch_recovery | timed_out | False | front / rear | 0.375 | 0.235 | — | 44.87 | 0.973 | 72.6 | 1.000 |
| slack_200_launch_recovery | goal_reached | True | rear / front | 0.080 | 0.245 | 36.34 | 2.15 | 0.984 | 44.8 | 1.000 |
| slack_1000 | goal_reached | True | front / rear | 0.434 | 1.315 | 25.03 | 1.05 | 0.992 | 50.3 | 0.999 |
| slack_20000 | goal_reached | True | indeterminate / rear | 0.450 | 1.391 | 22.55 | 1.41 | 0.987 | 51.9 | 1.000 |
| risk_10 | goal_reached | True | rear / rear | 0.167 | 0.272 | 35.87 | 5.98 | 0.936 | 54.5 | 0.999 |
| risk_30 | goal_reached | True | rear / rear | 0.456 | 0.249 | 40.00 | 4.23 | 0.950 | 65.1 | 0.999 |
| vmax_0p45 | goal_reached | True | indeterminate / rear | 0.403 | 0.238 | 21.14 | 1.19 | 0.935 | 74.3 | 1.000 |
| vmax_0p60 | goal_reached | False | rear / indeterminate | -0.064 | 0.202 | 26.30 | 10.75 | 0.585 | 78.7 | 1.000 |

Safe arrival requires a recorded goal event, terminal error ≤ 0.10 m, both continuous clearances ≥ 0.02 m, and complete trajectory/truth support. A blank means unavailable, not success or failure. Crossing side is classified against obstacle velocity at the relative crossing plane; indeterminate includes trajectories without a supported crossing. Low speed is truth-derived speed < 0.05 m/s over the execution interval, including startup; yield uses < 0.10 m/s before crossing. Smoothness uses filtered truth-derived jerk and yaw rate. Active RTF uses watchdog simulation time divided by steady time after the first request. Cost shares are the mean of per-result component/total ratios; `mean_slack_per_step` is weighted slack cost per horizon step, not slack distance.

## Observations and limits

- **Goal weight:** goal_0p1 gap 0.323 m, arrival 41.7 s, low-speed 1.6 s, side rear; goal_0p3 gap 0.052 m, arrival 38.8 s, low-speed 4.1 s, side rear; goal_3p0 gap 0.432 m, arrival 21.5 s, low-speed 1.8 s, side rear; goal_10p0 gap 0.458 m, arrival 19.0 s, low-speed 0.1 s, side rear.
- **Control weight:** ctrl_10x gap -0.101 m, arrival 64.3 s, low-speed 7.2 s, side front; ctrl_50x gap 0.278 m, arrival — s, low-speed 53.5 s, side front; ctrl_200x gap 0.375 m, arrival — s, low-speed 44.9 s, side front.
- **Slack weight:** slack_200 gap 0.080 m, arrival 36.3 s, low-speed 2.2 s, side rear; slack_1000 gap 0.434 m, arrival 25.0 s, low-speed 1.1 s, side front; slack_20000 gap 0.450 m, arrival 22.6 s, low-speed 1.4 s, side indeterminate.
- **Risk weight:** risk_10 gap 0.167 m, arrival 35.9 s, low-speed 6.0 s, side rear; risk_30 gap 0.456 m, arrival 40.0 s, low-speed 4.2 s, side rear.
- **Speed limit:** vmax_0p45 gap 0.403 m, arrival 21.1 s, low-speed 1.2 s, side indeterminate; vmax_0p60 gap -0.064 m, arrival 26.3 s, low-speed 10.8 s, side rear.

The impaired reference had gap 0.463 m, arrival 22.1 s and low-speed duration 1.8 s. A single run cannot establish a safety cliff or prove that a weight fixes front-pass stalling; no interpolation between tested weights should be treated as a safety guarantee.

## Calibration

The calibration contains 6 frames. Exact analytic control derivatives at reconstructed recorded full predicted rollout; condensed dynamic and static slack; original plan-specific MC seed and samples fixed per frame across weights. Shares are norm / sum of norms, not a decomposition of total norm.

The impaired baseline passed to the rear, as did all four goal-weight runs. Therefore these data do not test whether changing goal weight fixes *front-pass* stalling. In this sample, goal 10 reduced the observed low-speed duration from 1.85 s to 0.11 s and arrival time from 22.05 s to 18.97 s, while goal 0.3 reduced the gap to 0.052 m. This is descriptive evidence from one trial per setting, including startup in the low-speed measure.

The mean per-result control cost share in this run was 2.70% at baseline, rather than the previously cited 0.009%; the two may use different aggregation or datasets. Increasing control weight to 10× produced a collision (gap −0.101 m) and 50× and 200× timed out with 53.5 s and 44.9 s of low-speed time. Thus none of these increases supports improved performance. All three tested slack weights achieved safe arrival; the lowest tested value, 200, had only 0.080 m minimum gap, so the location of a safety cliff remains unresolved. Risk weights 10 and 30 both arrived safely but took 35.9 s and 40.0 s versus 22.1 s baseline. Speed 0.45 arrived safely in 21.1 s; speed 0.60 had a collision (gap −0.064 m) and 10.8 s low-speed time.

At baseline the selected pre-CPA frames show goal gradient norms of 17.8–24.7 and risk norms of 2.8–5.8, while the control gradient ranged from 0.008 to 1.025. At CPA −2.54 s the condensed slack gradient was 1209.9, versus goal 24.7; in the slack-free frame it was zero. This directly demonstrates large, state-dependent slack masking. The gradients are evaluated at the recorded baseline rollout, not re-optimized under each weight; component shares normalize by the sum of component norms and do not imply additive vector magnitudes.

## Round 2

First repeat the baseline and selected factors with independent seeds. Candidate exploratory combinations, each compared to its matched single-factor controls, are: (goal 3, control 1, risk 2, slack 1000), (goal 10, control 1, risk 2, slack 1000), and (goal 3, control 1, risk 30, slack 5000). These bracket the faster goal-weight observations, the safe slack-1000 result, and the more conservative high-risk result. A fourth exploratory check may use goal 3 and control 2× with default risk and slack, because 10× already collided; it must be treated as unvalidated. Pair each with adaptive versus fixed θ using matched seeds and frozen samples. These are simulation candidates, not validated optima.

## Reproducibility

Initial pre-launch failures, interrupted attempt, subsequent separately named recovery attempts, commands, evaluator logs and original recordings are retained. Exact tracked diff snapshots are stored before and after the study. See `trial_metrics.csv` and `trial_metrics.json` for all attempts, including failures, and per-trial `posthoc_metrics.json` for support diagnostics. Figures display completed encounter attempts and do not erase the failures.
