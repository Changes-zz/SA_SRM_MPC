# Results storage cleanup audit

Read-only measurement: no files in results/ were changed. Sizes are logical file bytes (decimal MB and GB), excluding symlink targets; counts include symlinks. Git status means at least one currently tracked path under the entry. References are literal entry-name matches in source/config scripts under the seven requested trees; dynamically constructed paths may be missed.

Total: **9,513 files, 1.344087 GB**. Raw .jsonl/.log/.mp4/.gif: **1.296552 GB**; all other files (including summaries, configs, code and other artifacts): **0.047536 GB**. These categories are extension-based, not a claim that all remaining files are lightweight.

## Inventory

| Entry | Files | MB | Git tracked | Category | Exact callers |
|---|---:|---:|---|---|---|
| `.hidden` | 1 | 0.000526 | yes | Redundant process / debugging | — |
| `07_R1_R2_acceptance_20261118` | 118 | 16.032802 | yes | Legacy referenced | `tools/r2_acceleration_validation.py`, `tools/r2_noise_sweep.py`, `tools/r2_seed_validation.py` |
| `08_R1_R2_completion_20261118` | 100 | 11.514733 | yes | Legacy referenced | `tools/r2_horizon_analysis.py` |
| `11_r2_q_optimization_20261118` | 12 | 4.280597 | yes | Legacy referenced | `tools/r2_q_compare.py` |
| `13_r3_closed_20261118` | 300 | 37.404151 | yes | Legacy referenced | `tools/r3_delayed_head_on.py`, `tools/replay_r3_head_on_approx.py` |
| `26_mixed_final_20261124` | 24 | 3.379585 | yes | Legacy referenced | `sa_srm_mpc_ros/tools/run_moving_lidar.sh` |
| `46_wall_confirmation_20261127` | 1,099 | 147.283866 | yes | Legacy referenced | `sa_srm_mpc_gazebo/config/lidar_real.yaml` |
| `48_scene_videos_20261127` | 26 | 2.642624 | yes | Legacy referenced | `tools/scene_video/record_scenes.py` |
| `50_rviz_videos_20261127` | 113 | 19.514679 | yes | Legacy referenced | `tools/scene_video/record_rviz_scenes.py` |
| `58_fragmented_lidar_geometry_20261129` | 537 | 76.230015 | yes | Core milestone | — |
| `85_triple_ratio_and_bubble_tuning` | 1,248 | 150.221237 | yes | Core milestone | — |
| `88_ab1_neighborhood_and_multiseed` | 1,432 | 160.519480 | yes | Core milestone | — |
| `89_risk_measure_comparison` | 1,196 | 157.347029 | no | Core milestone | — |
| `90_multiseed_and_stress_comparison` | 2,314 | 447.675678 | no | Core milestone | — |
| `91_occlusion_risk_comparison` | 989 | 109.998250 | no | Core milestone | — |
| `HANDOFF_20261207.md` | 1 | 0.015201 | yes | Redundant process / debugging | — |
| `HANDOFF_20261208_TUNED_WEIGHTS.md` | 1 | 0.007246 | yes | Redundant process / debugging | — |
| `HANDOFF_20261209.md` | 1 | 0.008628 | yes | Redundant process / debugging | — |
| `HANDOFF_20261214_RISK_COMPARISON.md` | 1 | 0.010960 | no | Redundant process / debugging | — |
| `final_acceptance_20261102` | 0 | 0.000000 | yes | Legacy referenced | `tools/make_presentation_figures.py`, `tools/make_risk_comparison_figure.py` |
| `performance_optimization_20261113` | 0 | 0.000000 | yes | Legacy referenced | `tools/summarize_performance_attempt.py`, `tools/validate_performance_optimization.py` |
| `r1_environment_stall_20261117` | 0 | 0.000000 | yes | Legacy referenced | `tools/r1_probe_runner.py` |
| `r1_lease_investigation_20261114` | 0 | 0.000000 | yes | Legacy referenced | `sa_srm_mpc_gazebo/test/run_dry_run.sh`, `sa_srm_mpc_gazebo/test/run_odom_fault.sh`, `sa_srm_mpc_gazebo/test/run_shadow.sh`, `sa_srm_mpc_gazebo/test/run_shadow_fault.sh`, `sa_srm_mpc_gazebo/test/summarize_logs.py` |
| `stage1_baseline` | 0 | 0.000000 | yes | Legacy referenced | `tools/verify_stage2_results.py` |
| `stage1_r1_optimization_20261114` | 0 | 0.000000 | yes | Legacy referenced | `sa_srm_mpc_gazebo/test/summarize_logs.py` |
| `stage1_validated` | 0 | 0.000000 | yes | Legacy referenced | `tools/make_presentation_figures.py` |
| `stage2_validated` | 0 | 0.000000 | yes | Legacy referenced | `tools/make_presentation_figures.py` |
| `stage3_validated` | 0 | 0.000000 | yes | Legacy referenced | `tools/make_presentation_figures.py` |
| `stage5_validation` | 0 | 0.000000 | yes | Legacy referenced | `tools/make_presentation_figures.py` |

## Core milestones

- `85_triple_ratio_and_bubble_tuning`: AB1 final parameter tuning.
- `88_ab1_neighborhood_and_multiseed`: AB1 neighborhood and four-scenario multiseed verification.
- `89_risk_measure_comparison`, `90_multiseed_and_stress_comparison`, and upcoming `91_occlusion_risk_comparison`: raw Gazebo evidence comparing five risk-measure baselines against SA_SRM_MPC. Reusable code is in `benchmarks/risk_measures/`; lightweight publication output belongs in `paper_results/risk_comparison/`.
- `58_fragmented_lidar_geometry_20261129`: optional historical baseline, superseded by AB1.

The inventory lists legacy tool-referenced entries and their exact literal callers. Review references and any dynamic paths before removal. All tracked historical files are preserved in Git commit `9cc91d38` to the extent they existed in that commit; untracked files require separate backup.

## Reversible options

**Option A:** archive the 5 redundant process/debug entries outside the repository, verify the archive, then use `git rm -r` for their tracked paths in a separate cleanup commit. Estimated logical working-tree reduction: **0.000043 GB**; repository object storage remains. Referenced entries and milestones stay.

**Option B:** archive every non-milestone entry externally, then back up and remove only `.jsonl` files beneath `trials/` within milestone entries while retaining their other files. Estimated logical working-tree reduction: **1.218853 GB** (0.976757 GB is milestone trial JSONL). This option also removes legacy-referenced entries: inspect the callers first. Keep summaries, CSV, JSON, Markdown and figures in retained milestones. Both options require verified external backups; neither has been executed.

These are logical-byte reductions, not guaranteed physical disk reclamation; compression, sparse files, hard links, Git objects and filesystem allocation affect actual savings.
