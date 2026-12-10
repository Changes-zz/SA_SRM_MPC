# 第一步：RViz 原生实时 HUD

已完成，仅更新遥测、显示和测试；未修改 KF、Random Loss、σ→θ、SRM、MPC 公式、相对权重或控制逻辑。

## 使用

在仓库根目录执行 `bash tools/view_gazebo_scene.sh crossing`，随 RViz 打开的原生 `MPC cost HUD` 即会订阅 `/sa_srm_mpc/cost_hud`。不需要录制或后期叠字。默认右上角，Right/Top=16 px，Width=900；右边距随视口尺寸自动保持。

本次新增：

- schema 1 向后兼容，增加可选 `horizon_label`、`sigma_end`、`theta_end`、`theta_saturated`、`status_label`。T 取实际 `dt_schedule` 之和，连续相同步长压缩为 `8×0.1+12×0.2` 等描述。
- 终端 σ/θ 取各目标预测末步的最大值；优先读取已有端点与完整数组。旧 Result 不携带 σ 时，HUD 使用原有 `align_prediction` 和 `compute_prediction_uncertainty`，对同一请求后验作只读观测；不重算目标、风险采样或求解器，不改变任何控制数据。
- θ=5 时显示橙色 SAT；worker >85 ms 标红。Goal / Control / Weighted Risk / Slack / Total、原值 /N 和份额保留。
- 仅使用新鲜、有效 scene 的状态。coasting 显示 COASTING；上游明确提供 `blackout_active=true` 时显示 BLACKOUT，二者同时存在时显示 BLACKOUT / COASTING。正常时隐藏横幅。没有端点显示 `--`，不将缺失值伪装为零。
- 原生插件支持 T≠N×dt；旧消息缺少新字段时仍显示原有指标。过期 0.5 s 后清空数值、SAT 和状态。默认视角已给轨迹及目标点留出 HUD 之外的空间。

## 验收

- `colcon build` 成功重编 `runtime_ros` 中 sa_srm_mpc_ros、sa_srm_mpc_rviz、sa_srm_mpc_gazebo，见 [最终编译日志](logs/colcon_build_final.log)。
- 全量算法测试 **287 passed**，见 [日志](logs/pytest_algorithms_retry.log)；全量 ROS 测试 **335 passed**，见 [日志](logs/pytest_ros_retry.log)。共 **622 项通过**，其中 HUD 相关 37 项。首轮沙箱端口/日志权限问题的日志也保留，调整运行权限与日志目录后全量重跑通过。
- [真实 crossing 实时截图](live_refined/rviz_live_hud.png)：RTF 目标 1.0，实际施加 0.01 m 扫描噪声与 0.05 s 延迟，HUD 完全由已编译原生插件绘制；无后期文字。实拍在约 10 s 后结束，仅用于显示验收，不声明完整导航结果。初版视角的短时实拍也保留在本目录根部。
- 独立只读话题 `/hud_contract_fixture` 的显示夹具截图（**不是实验指标**）：[非均匀 T=3.2 / SAT / 86 ms 标红 / 状态横幅](rviz_contract_nonuniform_sat.png)、[旧 schema 1 消息](rviz_contract_legacy.png)、[过期清空](rviz_contract_stale.png)。夹具期间无 `/jackal/cmd_vel` 发布者，见 [凭据](contract_receipt.json)。
- [控制完整性](control_integrity.json)：node 构造函数仅多读取 HUD 步长；结果回调仅扩展 HUD，原 result trace 与所有其他控制方法 AST 均未变化。改动为 6 个已跟踪文件（含插件头文件、测试）；算法文件及参数文件未变。[完整差异](changes.patch)。
- [清理凭据](cleanup.json)：本次 ROS/Gazebo/RViz 进程均已退出。`git diff --check` 通过。

历史 73/77 隔离副本及 78 视频未修改。它们的旧 schema 1 数据仍可由新插件读取；新端点遥测由本次更新的节点提供。
