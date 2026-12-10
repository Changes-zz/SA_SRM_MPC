# Round 7: AB1 Neighborhood Refinement & Multi-Seed Robustness

All trials ran headless at `RTF ≈ 1.0` in standard `scene1` (`v_max = 0.28 m/s`, `T = 2.0 s`, `N = 20`, `dt = 0.10 s`).

## Part A: Neighborhood Gate (3 cells/variant: `crossing` nominal+impaired, `dual` nominal)

| Variant | Safe / 3 | Mean crossing yaw (°) | Crossing min speed (m/s) | Crossing arrival (s) | Dual nominal (s) | Worst cylinder gap (m) | Mean P95 (ms) | Eligible |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| N0_AB1_anchor | 3/3 | 3.21 | 0.266 | 19.05 | 19.48 | 0.315 | 42.3 | True |
| N1_risk08 | 3/3 | 90.54 | 0.135 | 22.50 | 32.95 | 0.205 | 48.0 | False |
| N2_delta025 | 3/3 | 3.59 | 0.248 | 19.17 | 19.59 | 0.347 | 41.8 | True |
| N3_r08_d025 | 3/3 | 3.41 | 0.270 | 19.12 | 19.61 | 0.352 | 42.0 | True |
| N4_r08_mild_brake | 3/3 | 3.45 | 0.254 | 19.19 | 19.58 | 0.306 | 41.4 | True |
| N5_r08_d025_brake | 3/3 | 3.65 | 0.262 | 18.86 | 19.96 | 0.336 | 41.9 | True |

Selected for Part B 8/8 cross-scene validation: N0_AB1_anchor, N3_r08_d025, N2_delta025.

## Part B: Full 8-Cell Cross-Scene Validation

| Variant | Safe / 8 | Mean arrival (s) | Max arrival (s) | Worst cylinder gap (m) | Mean cylinder gap (m) | Worst wall gap (m) | Mean crossing yaw (°) | Dual nom / imp (s) | Mean SLSQP | Mean P95 (ms) | Mean risk integral |
|---|---:|---:|---:|---:|---:|---:|---:|---|---:|---:|---:|
| N0_AB1_anchor | 8/8 | 19.36 | 20.29 | 0.305 | 0.678 | 1.678 | 3.21 | 19.48 / 19.68 | 0.9968 | 36.8 | 3.32 |
| N3_r08_d025 | 8/8 | 20.74 | 30.63 | 0.317 | 0.681 | 1.682 | 3.41 | 19.61 / 30.63 | 0.9957 | 37.5 | 3.85 |
| N2_delta025 | 8/8 | 20.46 | 28.45 | 0.323 | 0.690 | 1.694 | 3.59 | 19.59 / 28.45 | 0.9963 | 37.0 | 3.82 |

## Part C: Multi-Seed Robustness Verification (`N0_AB1_anchor`, 5 runs/scenario = 20 runs total)

| Scenario | Safe / 5 | Seeds (incl. nominal) | Worst cylinder gap (m) | Mean cylinder gap (m) | Worst wall gap (m) | Mean arrival (s) | Max arrival (s) | Min SLSQP | Max P95 (ms) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| crossing | 5/5 | 1(nom),4401,4402,4403,4404 | 0.307 | 0.324 | 1.692 | 19.20 | 19.74 | 0.9947 | 39.8 |
| dual | 5/5 | 1(nom),4501,4502,4503,4504 | 0.168 | 0.304 | 0.200 | 22.91 | 34.69 | 0.9146 | 66.7 |
| mixed | 5/5 | 1(nom),4601,4602,4603,4604 | 0.211 | 0.309 | 1.138 | 21.02 | 26.40 | 0.9948 | 45.8 |
| occlusion | 5/5 | 1(nom),4701,4702,4703,4704 | 1.679 | 1.689 | 1.696 | 19.38 | 19.68 | 1.0000 | 22.2 |

**Multi-seed summary for `N0_AB1_anchor`**: **20/20** safe arrivals across 4 scenarios × 5 conditions (nominal + 4 impaired seeds each), overall worst cylinder gap **0.168 m**, worst wall gap **0.200 m**, slowest arrival **34.69 s**.

Recommended MPC root:

```bash
export SA_VIEW_MPC_ROOT="/home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/mpc_roots/N0_AB1_anchor"
```
