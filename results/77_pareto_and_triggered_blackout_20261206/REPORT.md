# Round 77: 45-second Pareto study and proximity-trigger smoke

Frozen commit `0841bbeb49f18f0a405f744d948e733063c74faf`. Part 1: 480/480 unique trial records, 0 numeric or consistency errors. Part 2: 24/24 valid records after a 2/2 smoke gate at a 0.35 s blackout.

## Part 1

The 45-second window still censored 4/480 arrivals; it is therefore not an uncensored arrival-time study. 0/480 trials failed the specified circle-gap collision-free threshold. Arrival means below condition on arriving within 45 s and can be biased; safe-arrival and penalized-time statistics retain all trials. An unsafe or non-arrival receives 50 s. Integrated risk includes duration exposure.

20 seeds per cell, 8 workers; 3 risk weights and 4 variants per scenario. The original Round 5 exogenous random streams through step 250 were preserved; additional samples extend the horizon. `no_srm` was executed independently for each weight, with risk weight zero in each block. All comparisons are comparator minus adaptive; two-sided matched Wilcoxon, 10,000 paired bootstrap resamples for mean differences, and Holm correction across the three comparisons for each metric and scenario/weight block. All tests, including nonsignificant tests and complete-case counts for arrival time, are in [part1_paired_deltas.csv](part1_paired_deltas.csv). SciPy warned that some tied or small samples require a normal approximation, so those p-values warrant caution. Figure stars indicate nondominated group means across arrival time, minimum gap, and integrated risk; because arrival means condition on arrival, this is not an uncensored individual-level frontier.

| Scenario | λ | Variant | n | Safe arrival | Arrived | Mean gap m | Mean arrival s | Mean risk integral |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| occlusion_recapture_close | 2 | adaptive | 20 | 1.000 | 1.000 | 0.406 | 23.825 | 3.358 |
| occlusion_recapture_close | 2 | theta0 | 20 | 1.000 | 1.000 | 0.405 | 23.730 | 3.381 |
| occlusion_recapture_close | 2 | theta5 | 20 | 0.950 | 0.950 | 0.403 | 23.189 | 3.491 |
| occlusion_recapture_close | 2 | no_srm | 20 | 1.000 | 1.000 | 0.415 | 22.425 | 3.300 |
| occlusion_recapture_close | 5 | adaptive | 20 | 1.000 | 1.000 | 0.438 | 25.720 | 3.095 |
| occlusion_recapture_close | 5 | theta0 | 20 | 1.000 | 1.000 | 0.435 | 25.585 | 3.201 |
| occlusion_recapture_close | 5 | theta5 | 20 | 1.000 | 1.000 | 0.449 | 25.900 | 2.952 |
| occlusion_recapture_close | 5 | no_srm | 20 | 1.000 | 1.000 | 0.415 | 22.425 | 3.300 |
| occlusion_recapture_close | 10 | adaptive | 20 | 0.950 | 0.950 | 0.704 | 27.521 | 2.034 |
| occlusion_recapture_close | 10 | theta0 | 20 | 0.950 | 0.950 | 0.659 | 27.442 | 2.397 |
| occlusion_recapture_close | 10 | theta5 | 20 | 1.000 | 1.000 | 0.766 | 29.275 | 1.669 |
| occlusion_recapture_close | 10 | no_srm | 20 | 1.000 | 1.000 | 0.415 | 22.425 | 3.300 |
| heterogeneous_dual | 2 | adaptive | 20 | 1.000 | 1.000 | 0.326 | 26.410 | 5.252 |
| heterogeneous_dual | 2 | theta0 | 20 | 1.000 | 1.000 | 0.325 | 26.325 | 5.275 |
| heterogeneous_dual | 2 | theta5 | 20 | 1.000 | 1.000 | 0.330 | 26.745 | 5.280 |
| heterogeneous_dual | 2 | no_srm | 20 | 1.000 | 1.000 | 0.298 | 25.315 | 5.877 |
| heterogeneous_dual | 5 | adaptive | 20 | 1.000 | 1.000 | 0.373 | 28.680 | 4.936 |
| heterogeneous_dual | 5 | theta0 | 20 | 1.000 | 1.000 | 0.375 | 28.550 | 4.976 |
| heterogeneous_dual | 5 | theta5 | 20 | 0.950 | 0.950 | 0.374 | 28.974 | 5.025 |
| heterogeneous_dual | 5 | no_srm | 20 | 1.000 | 1.000 | 0.298 | 25.315 | 5.877 |
| heterogeneous_dual | 10 | adaptive | 20 | 1.000 | 1.000 | 0.557 | 31.955 | 3.909 |
| heterogeneous_dual | 10 | theta0 | 20 | 1.000 | 1.000 | 0.545 | 31.570 | 4.068 |
| heterogeneous_dual | 10 | theta5 | 20 | 1.000 | 1.000 | 0.579 | 33.125 | 3.716 |
| heterogeneous_dual | 10 | no_srm | 20 | 1.000 | 1.000 | 0.298 | 25.315 | 5.877 |

[Trial metrics](part1_trial_metrics.csv) · [Summary](part1_summary.csv) · [Paired comparisons](part1_paired_deltas.csv) · [Pareto figure](figures/fig1_uncensored_pareto_frontier.png)

## Part 2: proximity-triggered Gazebo blackout

The 0.35 s blackout was used for all 24 serial trials at nominal RTF 1.0, λ=2 (risk-off sets the weight to zero), with 0.01 m scan noise, 0.05 s delivery delay and the frozen six-seed manifest. Two smoke trials passed the trigger, active RTF ≥ 0.99, live terminal σ/θ rise while coasting, and same-ID recapture checks. Seed 1 had no directly logged pre-blackout controller result for the target; its increase is established between coasting samples, followed by recovery. The 0.55 s smoke receipts and traces remain in `smoke_055s_archived/`.

Trigger events: 24/24; clean one-shot blackout events: 24/24. Same-target, same-ID tracker coasting and recapture: 24/24. Directly logged terminal σ rise during coasting and recovery: 23/24. In `crossing_seed03_impaired_theta5`, the tracker shows same-ID coast and recapture but the first controller result arrived after the blackout, so its terminal σ transition cannot be directly assessed. Adaptive terminal θ rise and recovery: 6/6; risk-off: 6/6. Fixed-θ variants cannot show a θ rise by construction. Target IDs were matched to ground truth before or during blackout only for the audit; the trigger itself uses scans alone. Rise means a later coasting result exceeds the first coasting result, and recovery means a subsequent active result is lower than the coasting maximum. This criterion does not require a pre-blackout controller result, so the measurement baseline is explicitly within coasting.

24/24 records met post-hoc validity checks; minimum measured active RTF was 0.9995.

| Variant | n | Invalid | Triggered | σ transitions | θ transitions | Safe arrival | Mean gap (m) | Integrated risk | Arrival (s) | Worker P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| adaptive | 6 | 0 | 6 | 6 | 6 | 1.000 | 0.533 | 5.530 | 31.878 | 57.614 |
| theta0 | 6 | 0 | 6 | 6 | 0 | 0.667 | 0.354 | 7.393 | 31.472 | 59.312 |
| theta5 | 6 | 0 | 6 | 5 | 0 | 0.833 | 0.480 | 5.599 | 31.027 | 61.195 |
| no_srm | 6 | 0 | 6 | 6 | 6 | 0.833 | 0.404 | 7.635 | 30.550 | 54.179 |

Paired tests use comparator minus adaptive, two-sided Wilcoxon signed-rank tests, Holm correction over the three comparators within each metric, and 10,000-resample paired bootstrap confidence intervals for the mean difference. Six matched seeds provide limited power; ties and small samples can make the normal approximation inaccurate. Arrival-time comparisons include only matched seeds with observed arrivals. Integrated risk depends on exposure duration. All comparisons are in [part2_paired_deltas.csv](part2_paired_deltas.csv).

[Trial metrics](part2_trial_metrics.csv) · [Summary](part2_summary.csv) · [Paired comparisons](part2_paired_deltas.csv) · [Gazebo figure](figures/fig2_triggered_gazebo_blackout_ablation.png) · [Smoke audit](smoke_verification.json)

## Verification

Tracked git diff: empty; remaining owned processes: 0; remaining ROS/Gazebo processes: 0. Part 2 blackout unit tests passed. PNG integrity and record counts are recorded in [verification.json](verification.json); process details are in [cleanup.json](cleanup.json).
