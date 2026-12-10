# RViz 内实时 HUD（2026-12-02）

已将 Cost HUD 做成 RViz2 原生 Display 插件，固定于视口左上角。当前机器已编译安装，默认场景配置启用 HUD，旧黄色漂浮 cost 默认关闭。没有重新录制或修改任何视频。

![RViz 实时画面](rviz_live_hud.png)

显示 Raw、/N、仿真时刻、当前速度、worker 求解耗时、采纳状态以及四项 cost 占比；超过 100ms 时耗时行标红。面板宽度/位置与过期时间可在 RViz 的 MPC cost HUD 属性中调整。

## 验证

- 插件构建通过，安装于仓库 `runtime_ros/install/sa_srm_mpc_rviz`；见 `build.log`。
- 完整回归 **564 passed**，2 条既有 SLSQP 边界裁剪警告；见 `pytest.log`。新增测试验证加权值、完整 N、拒收状态、坏数据清除和数值溢出保护。
- 一轮实际 crossing UI 冒烟使用独立 ROS 域与 Gazebo 端口，只观察本轮自己的窗口，收到 **215 条真实控制器 HUD 消息**，所有消息的 cost 恒等式正确，小车到达。见 `hud_receipts.jsonl`、`smoke_receipt.json`、`crossing/`。
- 已人工检查实际 RViz 截图：固定面板、数字、占比条可见，黄色漂浮 cost 已关闭。停止控制器后超过 0.5s，面板显示 STALE 并清空数字，见下图。
- HUD 和遥测为只读显示改动；MPC 目标、权重、求解器、约束、周期、租约不变。原有 62/63 隔离结果和 MP4 不改动。

![过期数据清空](rviz_stale_hud.png)

复现本轮 UI 检查：source ROS Humble、perception_ws 和 runtime_ros 后执行本目录 `live_smoke.py`。原始输出目录不覆盖，再次执行前应复制到新的结果目录。脚本只截 PNG，不调用视频录制器。

使用方法和旧配置迁移见仓库 `sa_srm_mpc_rviz/README.md`。
