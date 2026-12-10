# High-contrast uncertainty SA-SRM ablation

Frozen baseline `0841bbe`. Tier 1: 320/320 receipts, 0 rows failing basic numeric checks. Tier 2: 24/24 receipts and 0 rows with recorded validity errors. This report retains unsafe and unsuccessful trials.

The Tier 1 results show metric-dependent tradeoffs rather than an across-the-board adaptive advantage. At λ=2 the single-crossing adaptive and θ0 groups both had 17/20 safe arrivals, while risk-off had 19/20; in the dual scenario adaptive and θ0 each had 6/20 and risk-off had 10/20. The diagnostic λ=10 greatly reduced safe arrivals. The inference tables below and CSVs give paired comparisons and uncertainty, rather than treating observed rate differences as significance.

## Design and limitations

See [DESIGN.md](DESIGN.md) for scenario generation, matching, statistical families and metric definitions. Tier 1 is a deterministic disc simulation, not Gazebo. Goal proximity alone defines arrival; continuous surface gap ≥0.02 m additionally defines safe arrival. The 30 s penalty for unsafe or unsuccessful Tier 1 runs exceeds the 25 s horizon. Risk is integrated over each observed execution, so comparisons include an exposure-duration effect. The θ min/median/max pool the first and terminal horizon entries; dynamic range is calculated over time at fixed terminal horizon. Solve times reflect eight-worker CPU contention.

Tier 2 uses two frozen scan-sector pulses, but the smoke showed that the first did not mask the target cylinder; only the second showed same-track covariance and θ rise and recovery. This limits claims that the design produced two target occlusions. Individual trial transition counts below are audited separately. The tracker σ is derived directly from recorded covariance; terminal forecast σ is reconstructed from logged posterior requests with the frozen prediction code because the unmodified controller does not log its full σ array. The reconstructed adaptive θ matched logged θ exactly in 275 smoke frames.

## Tier 1 descriptive results

| Scenario | λ | Variant | n | Safe arrivals | Mean gap (m) | Penalized time (s) | Integrated realized risk |
|---|---:|---|---:|---:|---:|---:|---:|
| occlusion_recapture_close | 2.0 | adaptive | 20 | 17/20 | 0.404 | 23.915 | 3.361 |
| occlusion_recapture_close | 2.0 | theta0 | 20 | 17/20 | 0.401 | 23.860 | 3.392 |
| occlusion_recapture_close | 2.0 | theta5 | 20 | 16/20 | 0.404 | 24.225 | 3.379 |
| occlusion_recapture_close | 2.0 | no_srm | 20 | 19/20 | 0.415 | 22.585 | 3.300 |
| occlusion_recapture_close | 10.0 | adaptive | 20 | 1/20 | 0.709 | 29.690 | 1.940 |
| occlusion_recapture_close | 10.0 | theta0 | 20 | 1/20 | 0.662 | 29.680 | 2.191 |
| occlusion_recapture_close | 10.0 | theta5 | 20 | 0/20 | 0.765 | 30.000 | 1.657 |
| occlusion_recapture_close | 10.0 | no_srm | 20 | 19/20 | 0.415 | 22.585 | 3.300 |
| heterogeneous_dual | 2.0 | adaptive | 20 | 6/20 | 0.322 | 28.175 | 5.245 |
| heterogeneous_dual | 2.0 | theta0 | 20 | 6/20 | 0.325 | 28.170 | 5.330 |
| heterogeneous_dual | 2.0 | theta5 | 20 | 6/20 | 0.330 | 28.185 | 5.281 |
| heterogeneous_dual | 2.0 | no_srm | 20 | 10/20 | 0.298 | 26.685 | 5.874 |
| heterogeneous_dual | 10.0 | adaptive | 20 | 0/20 | 0.558 | 30.000 | 3.903 |
| heterogeneous_dual | 10.0 | theta0 | 20 | 0/20 | 0.545 | 30.000 | 4.045 |
| heterogeneous_dual | 10.0 | theta5 | 20 | 0/20 | 0.580 | 30.000 | 3.716 |
| heterogeneous_dual | 10.0 | no_srm | 20 | 10/20 | 0.298 | 26.685 | 5.874 |

### Tier 1 Holm-adjusted comparisons

Rows below are the requested principal outcomes with Holm p<0.05; comparator minus adaptive. All comparisons, including nonsignificant tests, bootstrap 95% intervals and solve/slack metrics, are in [tier1_paired_deltas.csv](tier1_paired_deltas.csv). Holm correction is within the three comparators for each metric and block, not across metrics or blocks.

| Scenario | λ | Metric | Comparator | Mean Δ | Bootstrap 95% CI | Holm p |
|---|---:|---|---|---:|---|---:|
| occlusion_recapture_close | 2.0 | time_penalized_s | no_srm - adaptive | -1.330 | [-2.230, -0.610] | 0.0016 |
| occlusion_recapture_close | 2.0 | posthoc_risk_integral | theta0 - adaptive | 0.031 | [0.019, 0.045] | 0.0002 |
| occlusion_recapture_close | 10.0 | safe_arrival | no_srm - adaptive | 0.900 | [0.750, 1.000] | 0.0001 |
| occlusion_recapture_close | 10.0 | min_circle_gap_m | theta0 - adaptive | -0.046 | [-0.059, -0.035] | 0.0000 |
| occlusion_recapture_close | 10.0 | min_circle_gap_m | theta5 - adaptive | 0.057 | [0.042, 0.072] | 0.0000 |
| occlusion_recapture_close | 10.0 | min_circle_gap_m | no_srm - adaptive | -0.294 | [-0.337, -0.252] | 0.0000 |
| occlusion_recapture_close | 10.0 | time_penalized_s | no_srm - adaptive | -7.105 | [-8.020, -6.025] | 0.0004 |
| occlusion_recapture_close | 10.0 | posthoc_risk_integral | theta0 - adaptive | 0.251 | [0.190, 0.322] | 0.0000 |
| occlusion_recapture_close | 10.0 | posthoc_risk_integral | theta5 - adaptive | -0.283 | [-0.379, -0.188] | 0.0001 |
| occlusion_recapture_close | 10.0 | posthoc_risk_integral | no_srm - adaptive | 1.360 | [0.866, 1.710] | 0.0006 |
| heterogeneous_dual | 2.0 | min_circle_gap_m | no_srm - adaptive | -0.025 | [-0.039, -0.011] | 0.0167 |
| heterogeneous_dual | 2.0 | time_penalized_s | no_srm - adaptive | -1.490 | [-2.530, -0.585] | 0.0151 |
| heterogeneous_dual | 2.0 | posthoc_risk_integral | theta0 - adaptive | 0.084 | [0.017, 0.197] | 0.0084 |
| heterogeneous_dual | 2.0 | posthoc_risk_integral | theta5 - adaptive | 0.036 | [-0.084, 0.198] | 0.0296 |
| heterogeneous_dual | 2.0 | posthoc_risk_integral | no_srm - adaptive | 0.629 | [0.367, 0.913] | 0.0001 |
| heterogeneous_dual | 10.0 | safe_arrival | no_srm - adaptive | 0.500 | [0.300, 0.700] | 0.0047 |
| heterogeneous_dual | 10.0 | min_circle_gap_m | no_srm - adaptive | -0.260 | [-0.283, -0.236] | 0.0000 |
| heterogeneous_dual | 10.0 | time_penalized_s | no_srm - adaptive | -3.315 | [-4.770, -1.840] | 0.0151 |
| heterogeneous_dual | 10.0 | posthoc_risk_integral | no_srm - adaptive | 1.972 | [1.459, 2.534] | 0.0000 |

## Tier 2 smoke and descriptive results

Smoke active RTF: 1.000. Second-pulse target tracker σ was 0.050 → 0.108 → 0.050 m; terminal θ was 3.266 → 4.387 → 3.258. Target covariance rise and recapture was observed for pulse 1 in 0/24 trial traces and pulse 2 in 1/24; absence includes target association or trace failures, not proof of no physical occlusion.

| Variant | n | Invalid | Safe fraction | Mean gap (m) | Penalized time (s) | Integrated risk | Worker P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|
| adaptive | 6 | 0 | 0.833 | 0.486 | 37.432 | 6.144 | 54.219 |
| theta0 | 6 | 0 | 0.833 | 0.487 | 37.133 | 6.549 | 58.642 |
| theta5 | 6 | 0 | 0.833 | 0.426 | 40.267 | 6.643 | 56.501 |
| no_srm | 6 | 0 | 0.833 | 0.400 | 37.486 | 7.263 | 52.574 |

No listed primary Tier 2 comparison reaches Holm-adjusted p<0.05. The requested target uncertainty transition was observed in only 1/24 study trials, so this is not a general high-contrast verification of adaptive SRM. Paired tests and 10,000-resample confidence intervals are in [tier2_paired_deltas.csv](tier2_paired_deltas.csv). Six pairs give limited power; nonsignificant tests do not establish equivalence.

| Metric | Comparator | n | Mean Δ | Bootstrap 95% CI | Holm p |
|---|---|---:|---:|---|---:|
| safe_arrival | theta0 - adaptive | 6 | 0.000 | [0.000, 0.000] | 1.0000 |
| safe_arrival | theta5 - adaptive | 6 | 0.000 | [-0.500, 0.500] | 1.0000 |
| safe_arrival | no_srm - adaptive | 6 | 0.000 | [-0.500, 0.500] | 1.0000 |
| min_circle_gap_m | theta0 - adaptive | 6 | 0.001 | [-0.078, 0.078] | 1.0000 |
| min_circle_gap_m | theta5 - adaptive | 6 | -0.060 | [-0.312, 0.158] | 1.0000 |
| min_circle_gap_m | no_srm - adaptive | 6 | -0.086 | [-0.426, 0.213] | 0.9375 |
| time_penalized_s | theta0 - adaptive | 6 | -0.299 | [-2.270, 1.726] | 0.9375 |
| time_penalized_s | theta5 - adaptive | 6 | 2.834 | [-27.440, 33.788] | 0.9375 |
| time_penalized_s | no_srm - adaptive | 6 | 0.054 | [-29.666, 33.113] | 0.9375 |
| posthoc_risk_integral | theta0 - adaptive | 6 | 0.405 | [-0.721, 1.689] | 1.0000 |
| posthoc_risk_integral | theta5 - adaptive | 6 | 0.499 | [-2.737, 4.248] | 1.0000 |
| posthoc_risk_integral | no_srm - adaptive | 6 | 1.119 | [-3.423, 6.777] | 1.0000 |
| worker_p95_ms | theta0 - adaptive | 6 | 4.423 | [-6.004, 18.101] | 1.0000 |
| worker_p95_ms | theta5 - adaptive | 6 | 2.282 | [-10.567, 15.195] | 0.9375 |
| worker_p95_ms | no_srm - adaptive | 6 | -1.645 | [-16.810, 15.464] | 1.0000 |

## Verification

Tracked mainline diff empty: True. Expected Tier 1 cell set matches: True. Valid PNG checks: 3/3. Experiment-owned and checked ROS/Gazebo process cleanup: True. Data integrity passed: True; full experiment acceptance passed: False, because the intended two target transitions were not observed consistently. Detailed checks are in [verification.json](verification.json) and [cleanup.json](cleanup.json).

The initial parallel harness encountered an invalid-speed exception from floating-point boundary drift before some receipts were written. The harness was corrected to clamp only drift within 1e-9 m/s and resumed; existing completed receipts were retained. The single smoke was a separate preflight, not one of the 24 study cells.

## Unsafe Gazebo outcomes

The following reached the goal but had negative cylinder surface gaps under the evaluation disc model. They remain in all trial-level summaries and receive the 90 s penalty.

| Trial | Minimum cylinder gap (m) |
|---|---:|
| crossing_seed00_impaired_theta5 | -0.090 |
| crossing_seed01_impaired_no_srm | -0.093 |
| crossing_seed04_impaired_adaptive | -0.098 |
| crossing_seed04_impaired_theta0 | -0.099 |

Active RTF ≥0.99: 24/24; observed range 0.9994–0.9997.
