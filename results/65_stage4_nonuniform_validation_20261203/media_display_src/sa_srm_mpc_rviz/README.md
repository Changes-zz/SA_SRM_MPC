# RViz 实时 MPC Cost HUD

`sa_srm_mpc_rviz/CostHUD` 是真正的 RViz2 Display 插件，固定在视口左上角，使用半透明深色底色，不随相机或机器人位置移动。它只订阅 `/sa_srm_mpc/cost_hud`，不发布控制命令。

默认 `lidar_scene_view.rviz` 已启用 HUD，并关闭旧黄色悬浮 cost Marker。原场景启动脚本下次启动 RViz 即可加载。当前机器已编译安装；其他机器的构建命令见仓库 README（需包含本包）。

现有 RViz 窗口需要重启后读取新插件/默认配置。使用自定义配置时，可在 Add → By display type 中添加 `sa_srm_mpc_rviz/CostHUD`，选择 `/sa_srm_mpc/cost_hud`；如还显示旧文字，取消勾选 `MPC cost breakdown`。

可在 Displays → MPC cost HUD 调整：

- Width：面板屏幕宽度，默认 900 px；视口较小时自动缩小以避免截断。
- Left / Top：相对视口左上角的像素偏移，默认 12 px。
- Stale timeout：无新数据时清空数值的墙钟超时，默认 0.5 s。
- Topic：遥测话题，默认 `/sa_srm_mpc/cost_hud`。

五列为 Goal、Control、Weighted Risk、Slack、TOTAL，第一行 Raw，第二行 `/N`；Risk/Slack 已包含相应权重，TOTAL 等于四项之和。横条显示四项占比。N 来自完整预测时域，不是执行前缀的 3 步。

显示最新完成结果的时间、当前控制器自定位速度、worker elapsed 和 ACCEPTED/REJECTED。超过 100 ms 的耗时行变红。被拒收的候选也显示并明确标注，不能视作执行计划。数据无效或中断时清空数字，不沿用旧读数；小车到达后不再产生新结果，随后显示 STALE 属于预期行为。

控制器仅发送已有代价与少量标量；绘制、归一化和占比计算在 RViz 进程完成。不重新求解 MPC，不改代价/权重、约束、预测、控制周期或租约。

历史 `results/62_*`、`results/63_*` 隔离源码与视频保持原样。这些历史控制器副本不会自动获得新话题；新 HUD 默认连接当前主工作区控制器。

实测截图与验证记录见 `results/64_rviz_live_cost_hud_20261202/`。
