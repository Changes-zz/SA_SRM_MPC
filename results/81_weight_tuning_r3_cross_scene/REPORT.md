# Round 3 — cross-scene validation

32 of 32 encounters recorded across four configurations, four canonical scenarios and two scan conditions. Nominal seed 1; impaired seeds 4401, 4501, 4601, 4701. Occlusion continues 8 seconds after goal.

| Configuration | Safe / 8 | Nominal / 4 | Impaired / 4 | Cylinder mean / worst (m) | Wall mean / worst (m) | Mean arrival (s) | Low speed (s) | SLSQP | P95 (ms) | Risk integral |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| C0_base | 7/8 | 4/4 | 3/4 | 0.677 / -0.050 | 1.316 / 0.247 | 31.388 | 2.568 | 0.971 | 50.272 | 5.612 |
| C1_g3 | 8/8 | 4/4 | 4/4 | 0.753 / 0.418 | 1.434 / 0.720 | 25.769 | 1.640 | 0.993 | 49.475 | 4.835 |
| C3_g10 | 8/8 | 4/4 | 4/4 | 0.743 / 0.385 | 1.399 / 0.741 | 29.690 | 1.830 | 0.993 | 50.476 | 6.159 |
| C5_g6_s2000 | 8/8 | 4/4 | 4/4 | 0.729 / 0.393 | 1.431 / 0.865 | 24.419 | 1.787 | 0.987 | 50.267 | 5.247 |

## All encounters

| Configuration | Scenario | Condition | Outcome | Safe | Cylinder gap | Wall gap | Arrival | SLSQP | P95 ms |
|---|---|---|---|---|---:|---:|---:|---:|---:|
| C0_base | crossing | nominal | goal_reached | True | 0.465 | 1.455 | 21.690 | 1.000 | 46.740 |
| C0_base | crossing | impaired | goal_reached | False | -0.050 | 0.247 | 35.120 | 0.822 | 66.675 |
| C0_base | dual | nominal | goal_reached | True | 0.329 | 1.497 | 47.220 | 0.972 | 49.488 |
| C0_base | dual | impaired | goal_reached | True | 0.404 | 1.221 | 46.870 | 0.983 | 55.463 |
| C0_base | mixed | nominal | goal_reached | True | 0.437 | 1.508 | 21.990 | 1.000 | 48.150 |
| C0_base | mixed | impaired | goal_reached | True | 0.431 | 1.237 | 25.600 | 0.996 | 54.308 |
| C0_base | occlusion | nominal | goal_reached | True | 1.710 | 1.700 | 32.400 | 1.000 | 40.712 |
| C0_base | occlusion | impaired | goal_reached | True | 1.694 | 1.666 | 20.210 | 0.995 | 40.643 |
| C1_g3 | crossing | nominal | goal_reached | True | 0.447 | 1.459 | 21.720 | 1.000 | 51.965 |
| C1_g3 | crossing | impaired | goal_reached | True | 0.473 | 1.414 | 22.230 | 1.000 | 47.331 |
| C1_g3 | dual | nominal | goal_reached | True | 0.429 | 1.522 | 32.090 | 1.000 | 52.859 |
| C1_g3 | dual | impaired | goal_reached | True | 0.418 | 0.720 | 47.050 | 0.958 | 61.107 |
| C1_g3 | mixed | nominal | goal_reached | True | 0.420 | 1.462 | 22.260 | 0.996 | 51.997 |
| C1_g3 | mixed | impaired | goal_reached | True | 0.438 | 1.524 | 22.240 | 1.000 | 52.593 |
| C1_g3 | occlusion | nominal | goal_reached | True | 1.678 | 1.676 | 19.720 | 0.995 | 39.605 |
| C1_g3 | occlusion | impaired | goal_reached | True | 1.722 | 1.700 | 18.840 | 1.000 | 38.340 |
| C3_g10 | crossing | nominal | goal_reached | True | 0.424 | 1.565 | 20.730 | 1.000 | 48.668 |
| C3_g10 | crossing | impaired | goal_reached | True | 0.434 | 1.493 | 21.640 | 0.995 | 47.169 |
| C3_g10 | dual | nominal | goal_reached | True | 0.385 | 0.741 | 66.030 | 0.977 | 59.967 |
| C3_g10 | dual | impaired | goal_reached | True | 0.442 | 1.158 | 43.150 | 0.991 | 54.743 |
| C3_g10 | mixed | nominal | goal_reached | True | 0.476 | 1.376 | 24.340 | 0.996 | 52.855 |
| C3_g10 | mixed | impaired | goal_reached | True | 0.410 | 1.485 | 22.830 | 0.991 | 52.494 |
| C3_g10 | occlusion | nominal | goal_reached | True | 1.696 | 1.680 | 19.270 | 0.995 | 42.416 |
| C3_g10 | occlusion | impaired | goal_reached | True | 1.674 | 1.694 | 19.530 | 1.000 | 45.497 |
| C5_g6_s2000 | crossing | nominal | goal_reached | True | 0.405 | 1.542 | 20.840 | 1.000 | 46.017 |
| C5_g6_s2000 | crossing | impaired | goal_reached | True | 0.435 | 1.473 | 21.880 | 1.000 | 47.078 |
| C5_g6_s2000 | dual | nominal | goal_reached | True | 0.419 | 1.440 | 31.200 | 0.997 | 50.483 |
| C5_g6_s2000 | dual | impaired | goal_reached | True | 0.426 | 0.865 | 34.790 | 0.957 | 68.618 |
| C5_g6_s2000 | mixed | nominal | goal_reached | True | 0.393 | 1.274 | 24.300 | 0.992 | 43.814 |
| C5_g6_s2000 | mixed | impaired | goal_reached | True | 0.397 | 1.481 | 23.940 | 0.955 | 57.996 |
| C5_g6_s2000 | occlusion | nominal | goal_reached | True | 1.660 | 1.676 | 19.490 | 0.995 | 46.565 |
| C5_g6_s2000 | occlusion | impaired | goal_reached | True | 1.695 | 1.700 | 18.910 | 1.000 | 41.566 |

## Interpretation

Configurations with 8/8 safe arrivals: C1_g3, C3_g10, C5_g6_s2000.
C3_g10: 6/6 safe in dual, mixed and occlusion; no observed unsafe or indeterminate cases in these six trials.
C5_g6_s2000: 6/6 safe in dual, mixed and occlusion; no observed unsafe or indeterminate cases in these six trials.
Recommendation: C5_g6_s2000 has the fastest mean arrival among the observed 8/8 candidates; compare its clearances and risk above with the baseline before selection.
The baseline impaired crossing reached the goal but its −0.050 m cylinder gap indicates a collision. This differs from its safe Round 2 crossing results and shows run-to-run variation under nominally matched conditions.
Neither C3 nor C5 collided in the six harder-scene trials, but safety did not imply uniform performance gains: C3 nominal dual took 66.03 s, versus 47.22 s baseline, 32.09 s C1 and 31.20 s C5, with a pronounced loop. C5 mixed was slower than C1 in both conditions; its impaired dual P95 was 68.62 ms and its mixed impaired SLSQP success was 95.5%.
For an advisor-facing trade-off, C5 is the observed speed leader (24.42 s mean, worst cylinder gap 0.393 m), whereas C1 has a larger worst cylinder gap (0.418 m), lower mean realized risk integral (4.835 versus 5.247), and higher mean solver success (99.35% versus 98.69%), at 25.77 s mean arrival. C3 remains a safe observed alternative but its 29.69 s mean and dual delay weaken its case here. These are descriptive comparisons of one matched pair per scenario, not statistically established rankings.

## Three-round synthesis

Round 1 was an exploratory one-factor crossing study: goal 10 improved its single impaired arrival (18.97 s versus 22.05 s baseline), while 10× control weight and speed 0.60 m/s each produced a collision. Round 2 repeated crossing under nominal and two impaired seeds: baseline, C1, C3 and C5 each achieved 3/3 safe arrivals; their mean arrivals were 24.73, 22.98, 21.25 and 21.28 s respectively. Round 3 tests these candidate weights in distinct canonical scenes, retaining the per-cell results above. These samples do not prove a generally safe parameter range.

Round 2 crossing results motivate the candidates, but its three matched conditions and this two-condition-per-scene sample do not establish collision probabilities or general safety. The Round 3 crossing seed 4401 and nominal conditions overlap Round 2; these are not independent replications. Safe arrival requires a goal event, terminal error ≤ 0.10 m, cylinder and wall gaps ≥ 0.02 m, and complete trajectory and truth support. For occlusion, clearance and safety also include the recorded post-goal hold (at least 7.75 s audited); other metrics end at arrival, including the risk integral. Means are omitted if any constituent metric is missing; plotted arrival means use available arrivals only. See trial metrics for costs, smoothness, retry rates, and RTF; execution log retains launch failures.
