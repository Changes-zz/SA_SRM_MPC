# Stage 3 独立数值验收

| 核验项 | 通过 |
|---|---|
| A_distance_loss_decreases | True |
| B_closing_loss_increases | True |
| C_receding_equals_proximity | True |
| D_random_losses_bounded | True |
| theta_zero_equals_empirical_mean | True |
| fixed_loss_risk_nondecreasing | True |
| weights_nonnegative | True |
| weights_normalized | True |
| weights_nondecreasing | True |
| constant_loss_invariant | True |
| risk_within_sample_bounds | True |
| joint_mean_recovered | True |
| joint_covariance_recovered | True |
| same_candidate_exact_repeat | True |
| evaluation_does_not_draw_randomness | True |
| candidate_risks_differ | True |

ρ(theta=0) = 0.350000000000
ρ(theta_max) = 0.785973717136

候选轨迹仅用于独立风险评价，不代表经过 MPC 优化或具有避障保证。
