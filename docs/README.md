# 文档索引

从这里按主题查找任务书、算法报告、运行说明和实验记录。文档已集中归档，实验图、日志和数据仍位于项目的 `results/` 中；报告里的数据链接已经更新。

| 目录 | 内容 |
|---|---|
| [01 任务书与总体设计](01_任务书与总体设计/) | 算法任务书、ROS/Gazebo 设计 |
| [02 阶段说明与报告](02_阶段说明与报告/) | Stage 1–5 使用说明和报告 |
| [03 项目验收与性能](03_项目验收与性能/) | 最终验收和性能优化报告 |
| [04 实验报告与记录](04_实验报告与记录/) | R1、诊断、实验条件和工作日志 |
| [05 模块使用说明](05_模块使用说明/) | MPC、ROS、Gazebo 等模块说明 |

[实验数据目录说明](结果目录说明.md)介绍 `results/` 的分类及兼容旧路径的方式。整理前原始文档保存在 [备份包](99_整理前文档备份.tar.gz)；[文档迁移清单](文档迁移清单.json)列出旧位置与新位置。实验生成的验收记录与历史源码快照保留在相应数据集内。

**当前 R1：**负速度适配后，90°、180° 和 0.2 m 实验到达并停车；1 m 实验因观察中断而停止，停顿根因尚未确认，R1 未完成验收。详见 [R1 按主题与时间索引](R1_INDEX.md) 和 [最新调查](04_实验报告与记录/r1_environment_stall_20261117/REPORT.md)。旧报告描述的是其各自实验时点，不代表当前状态。

## 任务与总体说明

- [算法实现任务书](01_任务书与总体设计/SA_SRM_MPC_算法实现任务书.md)
- [项目说明](../README.md)
- [最终验收报告](03_项目验收与性能/FINAL_ACCEPTANCE_REPORT.md)

## 阶段文档

- Stage 1：[报告](02_阶段说明与报告/STAGE1_REPORT.md)
- Stage 2：[说明](02_阶段说明与报告/STAGE2_README.md)、[报告](02_阶段说明与报告/STAGE2_REPORT.md)
- Stage 3：[说明](02_阶段说明与报告/STAGE3_README.md)、[报告](02_阶段说明与报告/STAGE3_REPORT.md)
- Stage 4–5：[说明](02_阶段说明与报告/STAGE45_README.md)、[Stage 4 报告](02_阶段说明与报告/STAGE4_REPORT.md)、[Stage 5 报告](02_阶段说明与报告/STAGE5_REPORT.md)

## ROS / Gazebo 与性能

- [ROS 2 / Gazebo 集成设计（调查与计划）](01_任务书与总体设计/ROS2_GAZEBO_INTEGRATION_DESIGN_20261113.md)
- [R0 适配包说明与运行方法](05_模块使用说明/sa_srm_mpc_ros/README.md)
- [R1 启动方法](05_模块使用说明/sa_srm_mpc_ros/R1_README.md)、[Gazebo 测试包](05_模块使用说明/sa_srm_mpc_gazebo/README.md)与 [R1 报告索引](R1_INDEX.md)
- [性能优化报告](03_项目验收与性能/PERFORMANCE_OPTIMIZATION_REPORT_20261113.md)
- [2026-11-14 Stage 1 性能修复与 R1 验证报告](04_实验报告与记录/stage1_r1_optimization_20261114/REPORT.md)

## 结果和审计

- [最终验收数据与工作日志](04_实验报告与记录/final_acceptance_20261102/WORK_LOG.md)
- [性能优化工作日志](04_实验报告与记录/performance_optimization_20261113/WORK_LOG.md)
- [展示图说明](04_实验报告与记录/presentation_figures_20261103/README_图表说明.md)
- [风险对比图说明](04_实验报告与记录/presentation_risk_comparison_20261103/README.md)
