# 工作流与交接停点

- 停止原因：首个 0.2 m Gazebo 运动试验触发独立监视 `nonzero command persisted past plan expiry`。按照任务书停止，仿真和控制进程已结束，无进程残留。停止不是因为账户额度不足。
- Git 分支 `codex/stage1-r1-performance`，HEAD `ca0f0750fca57234eebe1fc3f7b7f5ad1709b106`；原有未提交工作仍在。基线源码和 ROS 适配器快照 `baseline/source/`、哈希 `baseline/sha256.txt`；未提交、不执行清理或覆盖。
- 数学和离线性能候选已通过预先固定的门槛；新 solver 保留于 `mpc/analytic_solver.py`，原 `mpc/mpc_solver.py` 不变。ROS worker 使用候选且只冷启动；`node.py` 当前强制 `shadow_mode=True`，禁止物理运动命令。不要解除锁或降低监视门槛后直接重试。
- 已完成：原有 167 项、新/ROS 51 项自动化测试；24 组导数差分、36 对固定输入比较、四组离线闭环；零速 ROS 影子时序和独立进程组回收；首次有监视的 Gazebo 短目标运行及安全停止。
- 未完成：真实运动中计划期限是否得到驱动执行确认、真实运动故障注入、停车验收；直线长距离、90°/180°、近目标 Gazebo 闭环；R1 最终验收及 R2。
- 下次优先：只读复核 [REPORT.md](REPORT.md) 与 `d2_short/` 原始 trace、odom、cmd、guard；重新设计不运动的端到端诊断，记录监视器收到 `/clock`、收到 Twist、匹配 plan ID 与执行边界 ACK 的同一稳态时间线。现有报警可能与跨话题顺序有关，但没有证据排除真实超期。只有更严格的独立验证通过后再讨论运动。
- 每次继续前读取账户额度：5 小时或周窗口中较低剩余比例低于 5% 时，先更新本文件并停止；不要创建自动续跑。此记录已写入，不需要依赖对话上下文。
