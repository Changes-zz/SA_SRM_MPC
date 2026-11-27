# R1 文档与实验索引

[返回文档总目录](README.md)。报告按主题和时间集中整理，轨迹、原始日志、图片和回退快照保留在 `results/`；各条链接直接指向对应材料。历史报告中的结论反映当时的状态，不覆盖后续结果。

## 先看执行适配的后续结论

- [2026-11-18 按时间执行计划与 R3-A 影子报告](04_实验报告与记录/01_R1执行与时序/r1_timed_r3_shadow_20261118/REPORT.md)：当轮四个基础运动场景及四类运动故障检查通过。
- [源端停顿分层诊断](04_实验报告与记录/01_R1执行与时序/r1_source_diagnosis_20261118/REPORT.md)：保留历史数据中断的调查证据。
- [当前项目状态](PROJECT_STATUS.md)、[当前 Gazebo 入口](05_模块使用说明/sa_srm_mpc_gazebo/README.md)与[场景验证指南](06_场景验证/README.md)。

下面的专题与早期顺序表用于追溯问题，不能将 11 月 17 日的未完成状态当作当前总状态。

## 按问题查找

| 问题 | 报告 | 数据与补充说明 |
|---|---|---|
| 1.69 秒停顿定位 | [2026-11-18 调查](04_实验报告与记录/01_R1执行与时序/r1_environment_stall_20261117/REPORT.md) | [诊断与零运动原始数据](../results/r1_environment_stall_20261117)；历史根因尚未确认 |
| 有符号速度、一步恢复可行性 | [2026-11-17 报告](04_实验报告与记录/01_R1执行与时序/r1_signed_speed_20261117/REPORT.md) | [离线求解](../results/r1_signed_speed_20261117/offline_replay.json)、[场景统计](../results/r1_signed_speed_20261117/trial_summary.json) |
| 观察器与转向速度来源 | [2026-11-17 报告](04_实验报告与记录/01_R1执行与时序/r1_observer_turn_20261117/REPORT.md) | [速度回放](../results/r1_observer_turn_20261117/velocity_comparison.json)、[实验条件](04_实验报告与记录/01_R1执行与时序/r1_observer_turn_20261117/CRITERIA.md) |
| 观察超时、目标越过和制动 | [2026-11-17 报告](04_实验报告与记录/01_R1执行与时序/r1_boundary_braking_20261117/REPORT.md) | [离线制动分析](../results/r1_boundary_braking_20261117/offline_braking.json)、[试验条件](04_实验报告与记录/01_R1执行与时序/r1_boundary_braking_20261117/CRITERIA.md) |
| 异步求解与计划交接 | [2026-11-17 报告](04_实验报告与记录/01_R1执行与时序/r1_schedule_20261117/REPORT.md) | [边界对比](../results/r1_schedule_20261117/boundary_comparison.json)、[试验条件](04_实验报告与记录/01_R1执行与时序/r1_schedule_20261117/CRITERIA.md) |
| 静止速度噪声与状态时序 | [2026-11-17 报告](04_实验报告与记录/01_R1执行与时序/r1_state_timing_20261117/REPORT.md) | [逐场景诊断](../results/r1_state_timing_20261117/trial_diagnostics.json)、修复假设：[一](04_实验报告与记录/01_R1执行与时序/r1_state_timing_20261117/ROUND1_HYPOTHESIS.md) [二](04_实验报告与记录/01_R1执行与时序/r1_state_timing_20261117/ROUND2_HYPOTHESIS.md) [三](04_实验报告与记录/01_R1执行与时序/r1_state_timing_20261117/ROUND3_HYPOTHESIS.md)、[场景条件](04_实验报告与记录/01_R1执行与时序/r1_state_timing_20261117/SCENARIO_CRITERIA.md) |
| 指令期限与执行边界 | [2026-11-14 报告](04_实验报告与记录/01_R1执行与时序/r1_lease_investigation_20261114/REPORT.md) | [原报警调查](04_实验报告与记录/01_R1执行与时序/r1_lease_investigation_20261114/INVESTIGATION.md) |
| Gazebo / IBus 图形问题 | [2026-11-17 检查记录](04_实验报告与记录/05_环境诊断/gui_diagnosis_20261117/REPORT.md) | [图形启动日志](../results/gui_diagnosis_20261117/gui_launch.log) |

## 早期历史顺序

1. [2026-11-13 Gazebo 接口与性能初查](04_实验报告与记录/01_R1执行与时序/r1_20261113/REPORT.md)。
2. [2026-11-14 Stage 1 解析梯度与 R1 优化](04_实验报告与记录/04_算法性能与展示/stage1_r1_optimization_20261114/REPORT.md)：[验收条件](04_实验报告与记录/04_算法性能与展示/stage1_r1_optimization_20261114/ACCEPTANCE_CRITERIA.md)、[工作日志](04_实验报告与记录/04_算法性能与展示/stage1_r1_optimization_20261114/WORK_LOG.md)、[原始任务与背景](04_实验报告与记录/04_算法性能与展示/stage1_r1_optimization_20261114/任务书与历史背景.md)。
3. [2026-11-14 指令期限调查](04_实验报告与记录/01_R1执行与时序/r1_lease_investigation_20261114/REPORT.md)。
4. [2026-11-17 架构审查与 R1 尝试](04_实验报告与记录/01_R1执行与时序/r1_r2_20261117/REPORT.md)：[架构与条件](04_实验报告与记录/01_R1执行与时序/r1_r2_20261117/ARCHITECTURE_AND_CRITERIA.md)、[时序假设](04_实验报告与记录/01_R1执行与时序/r1_r2_20261117/B2_TIMING_HYPOTHESIS.md)、[工作日志](04_实验报告与记录/01_R1执行与时序/r1_r2_20261117/WORK_LOG.md)。名称中出现 R2 不表示 R2 已完成。
5. [状态时序](04_实验报告与记录/01_R1执行与时序/r1_state_timing_20261117/REPORT.md) → [计划调度](04_实验报告与记录/01_R1执行与时序/r1_schedule_20261117/REPORT.md) → [观察与停车](04_实验报告与记录/01_R1执行与时序/r1_boundary_braking_20261117/REPORT.md) → [转向调查](04_实验报告与记录/01_R1执行与时序/r1_observer_turn_20261117/REPORT.md) → [有符号速度](04_实验报告与记录/01_R1执行与时序/r1_signed_speed_20261117/REPORT.md)。

原始任务书与 Stage 1–5 报告请从 [文档总目录](README.md) 进入。历史 `baseline/source/` 中的 Markdown 属于源代码快照，不作为当前运行说明。
