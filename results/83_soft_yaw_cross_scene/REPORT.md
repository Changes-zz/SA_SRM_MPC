# Soft yaw cross-scene verification

Each cell is one headless trial, not a statistical estimate. The two C1_yaw_0p1 crossing cells are reused read-only from Round 4; all other candidate cells are new. Safety requires goal arrival, terminal error ≤ 0.10 m, cylinder and wall gaps ≥ 0.02 m, and complete trajectory and truth, including the occlusion hold.

| Configuration | Safe / 8 | Dual nominal | Dual impaired | Worst cylinder gap (m) | Mean arrival (s) |
|---|---:|---|---|---:|---:|
| C0_base | 7/8 | goal_reached (safe) | goal_reached (safe) | -0.050 | 31.39 |
| C1_g3 | 8/8 | goal_reached (safe) | goal_reached (safe) | 0.418 | 25.77 |
| C5_g6_s2000 | 8/8 | goal_reached (safe) | goal_reached (safe) | 0.393 | 24.42 |
| C1_yaw_0p5 | 6/8 | timed_out (not safe) | timed_out (not safe) | 0.246 | — |
| C1_yaw_0p1 | 6/8 | timed_out (not safe) | timed_out (not safe) | 0.206 | — |
| C1_yaw_0p04 | 8/8 | goal_reached (safe) | goal_reached (safe) | 0.347 | 32.70 |

## Crossing detail

| Configuration | Condition | Safe | Left yaw (°) | Left drift (m) | Min speed (m/s) | Crossing / CPA side | Arrival (s) | SLSQP |
|---|---|---|---:|---:|---:|---|---:|---:|
| C1_ref | nominal | True | 75.34 | 0.195 | 0.002 | rear / rear | 21.29 | 1.0000 |
| C1_ref | impaired | True | 179.89 | 0.312 | 0.000 | front / rear | 26.33 | 0.9658 |
| C1_yaw_0p04 | nominal | True | 73.57 | 0.237 | 0.001 | rear / rear | 21.21 | 1.0000 |
| C1_yaw_0p04 | impaired | True | 77.46 | 0.204 | 0.001 | rear / rear | 21.34 | 0.9953 |
| C1_yaw_0p1 | nominal | True | 5.64 | 0.048 | 0.079 | rear / rear | 19.69 | 1.0000 |
| C1_yaw_0p1 | impaired | True | 4.45 | 0.041 | 0.237 | rear / rear | 19.53 | 1.0000 |
| C1_yaw_0p5 | nominal | True | 1.73 | 0.013 | 0.060 | rear / rear | 19.54 | 1.0000 |
| C1_yaw_0p5 | impaired | True | 3.52 | 0.027 | 0.002 | rear / rear | 19.88 | 1.0000 |

## Verdict

Eight of eight safe arrivals: C1_yaw_0p04.
C1_yaw_0p1: dual outcomes timed_out, timed_out; crossing yaw excursions 5.64, 4.45°, crossing sides rear, rear.
C1_yaw_0p04: dual outcomes goal_reached, goal_reached; crossing yaw excursions 73.57, 77.46°, crossing sides rear, rear.
The 0p04 dual runs arrived after 82.24 s nominal and 44.42 s impaired; the nominal trajectory still looped near the goal before eventually converging. On crossing, 0p04 nearly stopped in both runs (minimum sampled speed about 0.001 m/s), so it did not retain the low-yaw, no-stop behavior. The reused 0p1 crossing runs passed behind with 4.45–5.64° left yaw and minimum speeds 0.079–0.237 m/s; the impaired speed trace avoids a full stop but has fluctuations, so smoothness should be assessed visually rather than treated as established by a scalar metric.

Recommend **C1_g3** for Gazebo/RViz inspection on cross-scene safety evidence: goal_weight=3.0, slack_weight=5000.0, control_diagonal=[0.1, 0.001], change_diagonal=[0.2, 0.002], risk weight=2.0; T=2.0 s, N=20, dt=0.1 s, M=64, v_max=0.28 m/s. Its crossing nose-whip remains unresolved.

The crossing window runs from the first controller request until y exceeds 1.2 m or control ends; yaw is wrapped relative to π/2. Minimum speed additionally requires y ≥ −0.7 m. Crossing-side and closest-approach-side classifications use different instants. Inspect the plotted speed traces before claiming smooth braking. Nominal scans use seed 1; impaired noise is 0.01 m, delay 0.05 s, seeds 4401/4501/4601/4701. Historical runs are matched conditions, not simultaneous or deterministic repeats. See verification.json for completeness, real-time factor, hold audits, tracked diff, and process status.

All four occlusion holds were requested for 8 s and pass the prior harness audit tolerance (≥7.75 s); the recorded endpoints span 7.992–8.000 s after the goal event.
