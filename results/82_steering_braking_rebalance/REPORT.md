# Round 4 — steering versus braking penalty rebalance

Recorded 18 encounters: 12/12 crossing and 6/6 cross-scene. Each cell is a single real-time headless run; these are descriptive observations, not probability estimates.

## Crossing results

| Configuration | Safe / 2 | Mean left yaw (°) | Mean left drift (m) | Mean min speed (m/s) | Mean first decel y (m) | Worst circle gap (m) | Mean arrival (s) | Mean raw SLSQP | Qualifies |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| C1_ref | 2/2 | 127.62 | 0.254 | 0.001 | 0.103 | 0.434 | 23.81 | 0.9829 | False |
| C1_yaw_0p1 | 2/2 | 5.04 | 0.044 | 0.158 | — | 0.481 | 19.61 | 1.0000 | True |
| C1_yaw_0p5 | 2/2 | 2.62 | 0.020 | 0.031 | -0.120 | 0.514 | 19.71 | 1.0000 | True |
| C1_yaw_1p5 | 2/2 | 8.66 | 0.036 | 0.006 | -0.126 | 0.514 | 21.14 | 1.0000 | True |
| C5_yaw_0p5 | 2/2 | 8.23 | 0.049 | 0.017 | -0.061 | 0.455 | 19.85 | 1.0000 | True |
| C5_yaw_1p5 | 2/2 | 6.67 | 0.040 | 0.020 | -0.088 | 0.477 | 19.95 | 1.0000 | True |

The predeclared selection ranks eligible candidates lexicographically by mean yaw excursion, mean left deviation, worst clearance (larger first), and arrival; see [SELECTION_RULE.md](SELECTION_RULE.md). The reference is excluded from eligibility by design. All means require two finite observations. First deceleration is the first sampled speed below 0.20 m/s after first reaching 0.20 m/s, so measurement noise can trigger the threshold; inspect the speed plot before interpreting it as sustained braking. The crossing window runs from first controller request to the first y > 1.2 m, or the end of the control interval if never reached. Yaw is wrapped relative to π/2 and min speed additionally requires y ≥ −0.7 m.

Selected **C1_yaw_0p5**; qualifying candidates in rank order: C1_yaw_0p5, C1_yaw_0p1, C5_yaw_1p5, C5_yaw_0p5, C1_yaw_1p5.
Mean yaw excursion changed from 127.62° to 2.62° and mean left drift from 0.254 m to 0.020 m. Both winner runs passed behind by the crossing and CPA classifications, with first deceleration at y = −0.088 m nominal and −0.153 m impaired. The impaired speed trace drops almost to zero and then rises sharply; the data show earlier braking, but do not establish smooth deceleration and reacceleration.

## Cross-scene comparison

| Configuration | Safe / 8 | Worst circle gap (m) | Worst wall gap (m) | Mean arrival (s) | Mean SLSQP | Mean P95 (ms) | Mean risk integral |
|---|---:|---:|---:|---:|---:|---:|---:|
| C0_base | 7/8 | -0.050 | 0.247 | 31.39 | 0.9710 | 50.27 | 5.61 |
| C1_g3 | 8/8 | 0.418 | 0.720 | 25.77 | 0.9935 | 49.47 | 4.83 |
| C5_g6_s2000 | 8/8 | 0.393 | 0.865 | 24.42 | 0.9869 | 50.27 | 5.25 |
| C1_yaw_0p5 | 6/8 | 0.246 | 1.004 | — | 0.9929 | 41.18 | 5.24 |

### Crossing encounter detail

| Configuration | Condition | Max left yaw (°) | Max left drift (m) | First decel y (m) | Min speed (m/s) | Crossing side | CPA side |
|---|---|---:|---:|---:|---:|---|---|
| C1_ref | nominal | 75.34 | 0.195 | 0.106 | 0.002 | rear | rear |
| C1_ref | impaired | 179.89 | 0.312 | 0.100 | 0.000 | front | rear |
| C1_yaw_0p5 | nominal | 1.73 | 0.013 | -0.088 | 0.060 | rear | rear |
| C1_yaw_0p5 | impaired | 3.52 | 0.027 | -0.153 | 0.002 | rear | rear |

The crossing-side and closest-approach-side classifications use different instants and can disagree; both are retained. Wrapped yaw excursions near 180° can reflect later turning while the robot is still below the y threshold, not only the initial 4–5 s nose-whip.

The winner achieved 6/8 observed safe arrivals. Failed arrivals: dual/nominal, dual/impaired.

Both dual runs timed out while looping near the goal, with minimum cylinder gaps of 0.246 m and 0.412 m; these are failed arrivals, not observed collisions. The winner passed both mixed and both occlusion runs, including the hold. Retain C1_g3 for its higher worst cylinder clearance and solver success in Round 3, or C5_g6_s2000 for its lower mean arrival; the rebalanced candidate is not recommended as a cross-scene replacement on this evidence. Its mean arrival is omitted because both dual runs lacked arrival times.

## Method and limitations

Nominal scan: noise 0, delay 0, seed 1. Impaired scan: noise 0.01 m, delay 0.05 s, scenario seeds 4401/4501/4601/4701. Occlusion clearance and safe arrival include the 8 s post-goal hold; other metrics end at arrival. Safety requires a goal event, terminal error ≤ 0.10 m, cylinder and wall gaps ≥ 0.02 m, and complete truth and trajectory support. Round 3 scorecards and overlays are read-only historical trials; matched conditions do not eliminate run-to-run variation. Objective weights are parameter changes only; the hypothesis about the optimizer’s cause is not directly proven by these observations. See verification.json for log completeness, RTF, processes and tracked diff.
