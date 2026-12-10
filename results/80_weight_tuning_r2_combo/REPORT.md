# Round 2 — canonical crossing repeatability

Three matched conditions per candidate: nominal, scan impairment seeds 4401 and 4402. Ranking was predeclared as safe-arrival count descending, then worst cylinder gap ≥ 0.25 m preferred, then mean low-speed duration ascending, mean arrival ascending, and SLSQP success descending. Missing mean arrival ranks last. Champion: **C1_g3**.

| Candidate | Safe/3 | Mean / worst cylinder gap (m) | Mean / worst wall gap (m) | Mean arrival (s) | Mean low-speed (s) | SLSQP | P95 (ms) | Risk integral |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| C0_base | 3/3 | 0.456 / 0.442 | 1.276 / 0.960 | 24.727 | 1.284 | 0.991 | 51.850 | 4.667 |
| C1_g3 | 3/3 | 0.441 / 0.435 | 1.368 / 1.100 | 22.983 | 1.345 | 0.996 | 49.432 | 4.719 |
| C2_g6 | 3/3 | 0.399 / 0.350 | 1.326 / 1.209 | 24.293 | 1.411 | 0.991 | 52.534 | 4.819 |
| C3_g10 | 3/3 | 0.418 / 0.414 | 1.498 / 1.399 | 21.253 | 1.494 | 1.000 | 48.365 | 4.369 |
| C4_g10_r5 | 3/3 | 0.435 / 0.401 | 1.300 / 1.045 | 25.070 | 1.613 | 0.977 | 58.747 | 4.977 |
| C5_g6_s2000 | 3/3 | 0.426 / 0.407 | 1.507 / 1.468 | 21.277 | 1.835 | 1.000 | 47.786 | 4.263 |
| C6_g6_v038 | 3/3 | 0.352 / 0.237 | 0.742 / 0.251 | 21.507 | 0.683 | 0.978 | 60.003 | 6.685 |
| C1_g3_no_srm | 3/3 | 0.450 / 0.434 | 1.472 / 1.424 | 23.253 | 2.042 | 0.981 | 55.433 | 4.534 |

## Matched encounters

| Candidate | Condition | Outcome | Safe | Circle gap | Wall gap | Arrival | Low speed | Risk integral | SLSQP |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|
| C0_base | nominal | goal_reached | True | 0.442 | 1.504 | 21.450 | 1.483 | 3.489 | 1.000 |
| C0_base | imp4401 | goal_reached | True | 0.445 | 0.960 | 27.500 | 0.796 | 5.984 | 0.993 |
| C0_base | imp4402 | goal_reached | True | 0.480 | 1.364 | 25.230 | 1.574 | 4.527 | 0.980 |
| C1_g3 | nominal | goal_reached | True | 0.435 | 1.494 | 21.100 | 1.663 | 4.099 | 1.000 |
| C1_g3 | imp4401 | goal_reached | True | 0.440 | 1.100 | 26.200 | 0.531 | 6.069 | 0.989 |
| C1_g3 | imp4402 | goal_reached | True | 0.446 | 1.511 | 21.650 | 1.840 | 3.990 | 1.000 |
| C2_g6 | nominal | goal_reached | True | 0.395 | 1.209 | 25.130 | 0.704 | 5.209 | 0.984 |
| C2_g6 | imp4401 | goal_reached | True | 0.350 | 1.279 | 26.110 | 1.808 | 4.979 | 0.989 |
| C2_g6 | imp4402 | goal_reached | True | 0.454 | 1.491 | 21.640 | 1.720 | 4.270 | 1.000 |
| C3_g10 | nominal | goal_reached | True | 0.422 | 1.399 | 21.830 | 1.349 | 4.826 | 1.000 |
| C3_g10 | imp4401 | goal_reached | True | 0.419 | 1.524 | 21.370 | 1.845 | 4.352 | 1.000 |
| C3_g10 | imp4402 | goal_reached | True | 0.414 | 1.571 | 20.560 | 1.290 | 3.929 | 1.000 |
| C4_g10_r5 | nominal | goal_reached | True | 0.401 | 1.503 | 21.280 | 1.696 | 4.385 | 1.000 |
| C4_g10_r5 | imp4401 | goal_reached | True | 0.477 | 1.351 | 28.890 | 2.791 | 4.875 | 0.938 |
| C4_g10_r5 | imp4402 | goal_reached | True | 0.427 | 1.045 | 25.040 | 0.352 | 5.671 | 0.992 |
| C5_g6_s2000 | nominal | goal_reached | True | 0.407 | 1.560 | 20.940 | 1.599 | 4.094 | 1.000 |
| C5_g6_s2000 | imp4401 | goal_reached | True | 0.436 | 1.468 | 21.980 | 2.084 | 4.534 | 1.000 |
| C5_g6_s2000 | imp4402 | goal_reached | True | 0.434 | 1.494 | 20.910 | 1.821 | 4.163 | 1.000 |
| C6_g6_v038 | nominal | goal_reached | True | 0.361 | 0.276 | 23.730 | 0.298 | 7.878 | 0.975 |
| C6_g6_v038 | imp4401 | goal_reached | True | 0.237 | 0.251 | 25.800 | 1.521 | 9.824 | 0.965 |
| C6_g6_v038 | imp4402 | goal_reached | True | 0.460 | 1.697 | 14.990 | 0.230 | 2.352 | 0.993 |
| C1_g3_no_srm | nominal | goal_reached | True | 0.434 | 1.481 | 22.970 | 2.078 | 4.536 | 0.974 |
| C1_g3_no_srm | imp4401 | goal_reached | True | 0.482 | 1.424 | 24.090 | 1.985 | 4.649 | 0.988 |
| C1_g3_no_srm | imp4402 | goal_reached | True | 0.434 | 1.509 | 22.700 | 2.063 | 4.418 | 0.982 |

## Candidate and ablation comparisons

- Goal-weight repeatability: C1_g3: safe 3/3, worst cylinder 0.435 m, mean arrival 22.983 s, mean low-speed 1.345 s, mean realized risk integral 4.719; C2_g6: safe 3/3, worst cylinder 0.350 m, mean arrival 24.293 s, mean low-speed 1.411 s, mean realized risk integral 4.819; C3_g10: safe 3/3, worst cylinder 0.414 m, mean arrival 21.253 s, mean low-speed 1.494 s, mean realized risk integral 4.369.
- Combination comparison: C3_g10: safe 3/3, worst cylinder 0.414 m, mean arrival 21.253 s, mean low-speed 1.494 s, mean realized risk integral 4.369; C4_g10_r5: safe 3/3, worst cylinder 0.401 m, mean arrival 25.070 s, mean low-speed 1.613 s, mean realized risk integral 4.977; C2_g6: safe 3/3, worst cylinder 0.350 m, mean arrival 24.293 s, mean low-speed 1.411 s, mean realized risk integral 4.819; C5_g6_s2000: safe 3/3, worst cylinder 0.407 m, mean arrival 21.277 s, mean low-speed 1.835 s, mean realized risk integral 4.263; C6_g6_v038: safe 3/3, worst cylinder 0.237 m, mean arrival 21.507 s, mean low-speed 0.683 s, mean realized risk integral 6.685.
- Matched SRM diagnostic and baseline: C1_g3: safe 3/3, worst cylinder 0.435 m, mean arrival 22.983 s, mean low-speed 1.345 s, mean realized risk integral 4.719; C1_g3_no_srm: safe 3/3, worst cylinder 0.434 m, mean arrival 23.253 s, mean low-speed 2.042 s, mean realized risk integral 4.534; C0_base: safe 3/3, worst cylinder 0.442 m, mean arrival 24.727 s, mean low-speed 1.284 s, mean realized risk integral 4.667. The numerical changes are descriptive, not evidence of causal generalization across scenes.

C3 goal 10 was safe in every condition and its 20.56–21.83 s arrival range was tighter and faster than C2, but its 1.29–1.85 s low-speed durations did not reproduce Round 1’s 0.11 s result. Relative to C3, C4 raised mean arrival by 3.82 s and did not improve worst cylinder or wall clearance. Relative to C2, C5 improved observed mean arrival and worst clearances, while low-speed duration increased. C6 reduced mean low-speed duration but its 0.237 m worst cylinder gap fell below the predeclared 0.25 m screening threshold; its realized risk and arrival range were also more variable.

C1 with SRM versus C1 without SRM had nearly identical worst cylinder clearance (0.435 versus 0.434 m), lower mean low-speed time (1.345 versus 2.042 s), and slightly faster mean arrival (22.983 versus 23.253 s), but a higher mean realized risk integral (4.719 versus 4.534). These three paired conditions suggest a stalling benefit in this sample; they do not establish a clearance or realized-risk benefit. Baseline stalling was 1.284 s, so the tuned champion did not improve mean stalling over C0 in this study.

The predeclared lexicographic rule places stalling ahead of arrival time: C2 ranks above C3 by only 0.084 s mean low-speed time even though C3 is about 3.04 s faster and has higher worst clearance. This is a fragile priority-dependent ranking, not evidence C2 dominates C3. Consider C3 as an alternative if arrival time is prioritized. The nominal case and two impaired scan seeds are matched conditions, not independent replications of every source of system variation.

## Interpretation and Round 3

The tuned 0.28 m/s ranking is: C1_g3, C2_g6, C3_g10, C4_g10_r5, C5_g6_s2000. The table gives the per-condition evidence for goal 10 versus goal 6, the risk-5 and slack-2000 combinations, and the 0.38 m/s candidate. The SRM ablation is paired by condition and its realized risk integral uses the same fixed post-hoc truth-based risk model for all runs.

**Top 2 for cross-scene validation:** C1_g3 (0.28 m/s champion) and C2_g6 (0.28 m/s runner-up under the predeclared rule). Evaluate both in dual, mixed, and occlusion before drawing conclusions beyond crossing. A 0.38 m/s speed increase is exploratory and its safety is shown above.

Safe arrival requires goal, terminal error ≤ 0.10 m, cylinder and wall gaps ≥ 0.02 m and complete truth/trajectory. Low-speed means speed below 0.05 m/s including startup. Cost shares average per-result component/total. Three conditions are a small, matched stress check and do not establish statistical generality. Failed pre-request launches remain in the trial metrics and execution log.
