# Gazebo 与 RViz 运动查看

[场景指南](README.md) · [墙体动态验证](墙体与动态验证.md)

使用已验证的仿真入口查看小车运动：同一个脚本启动 Gazebo、控制器、雷达感知和 RViz，显式设置 `gui=true dry_run=false shadow_mode=false`。显示节点独立挂接，不改变原有封板 launch 或算法配置。

## 已完成的场景

| 脚本参数 | 场景 | 已有验证 |
|---|---|---|
| `crossing` | scene1 墙体走廊 + 单动态圆柱横穿 | 属于已封板四场景 |
| `dual` | scene1 墙体走廊 + 双动态圆柱 | 属于已封板四场景 |
| `mixed` | scene1 墙体走廊 + 单动态圆柱 + 静态圆柱 | 属于已封板四场景，默认查看项 |
| `occlusion` | scene1 真实 L 墙遮挡与圆柱重现 | 属于已封板四场景 |
| `scene1_static` | scene1 静态墙体，默认从 (0,0) 行驶到 (2,0) | 已做静态运动冒烟，另有 90° 初始转向记录 |
| `demo_rectangular` | 12×6 m 小房间，默认从 (−4,−1) 行驶到 (−1,−1) | 已做小房间运动冒烟 |

四类动态场景的封板证据仍是 results/46 的 12 轮无噪声 + 4 轮轻扰动，16/16 到达。此查看脚本是交互演示入口，不会自动产生新的验收结论。详情见[封板报告](../04_实验报告与记录/07_墙体场景/scene1_wall_seal_20261127/REPORT.md)。

2026-11-29 的当前开发版本已将在线静态圆优化改为全量松弛解析消元 + KS 聚合，修复短雷达线段重复建模，沿用 0.28 m/s 场景速度。四场景各 3 轮正常、1 轮加噪延迟全部安全到达；这批结果单独记录在[方案 1 验证报告](../../results/54_condensed_static_20261129/README.md)，包括求解拒收和仍较慢的 dual 绕行。启动入口不变，重启仿真后加载本次代码。

2026-11-29 随后的A+B版本增加首步逃逸/近终点初值、动态松弛精确消元和雷达碎弧几何修复；完整16轮均安全到达，最小圆柱模型净距0.407m、墙距0.578m、最大P95 56.0ms，计划采纳率100%，542项回归通过。任务书目标、预测/SRM公式及2秒预测时域不变，近终点仍可能绕行；失败候选与最终对照见[58报告](../../results/58_fragmented_lidar_geometry_20261129/README.md)。重启仿真加载当前代码，启动命令不变。

## 启动

本机已有构建 overlay 时，在图形桌面的终端执行：

```bash
cd /home/changes/Research/SA_SRM_MPC
bash tools/view_gazebo_scene.sh mixed
```

脚本自动加载 ROS Humble、感知 overlay 和本项目 overlay，无需另开终端启动 RViz。首次使用新增节点前，按根 README 的构建命令重建 `sa_srm_mpc_ros` 和 `sa_srm_mpc_gazebo`，再加载 overlay。切换场景前用 Ctrl+C 退出，再运行：

```bash
bash tools/view_gazebo_scene.sh crossing
bash tools/view_gazebo_scene.sh dual
bash tools/view_gazebo_scene.sh occlusion
bash tools/view_gazebo_scene.sh scene1_static
bash tools/view_gazebo_scene.sh demo_rectangular
```

以上命令每次只运行一个。动态场景默认从世界坐标 (0,−1) 朝 +Y 行驶到 (0,4)，当前请求上限为 0.28 m/s；静态场景默认 0.2 m/s。启动后需等待 Gazebo 载入、机器人生成和控制器启动，随后会自动运动；到达目标后停车。避障或遮挡时出现减速/停车等待属于控制行为。

## 两个窗口看什么

- Gazebo：完整实体墙、动态/静态圆柱、小车实际运动。
- RViz：与当前 Gazebo 视觉模型一致的 3D 分层墙体（总高 5 m，自下而上为深绿、绿、黄、橙、红）、淡蓝地面、白色细网格、蓝色已行驶轨迹、车体模型、绿色 MPC 预测路径、雷达感知标记及分项 cost 文本，Fixed Frame 为 world。按用户后续“墙体也跟 Gazebo 一样”的要求，显示高度从最初指定的 1.5 m 改为与 Gazebo 一致的 5 m；这只影响静态背景显示。默认使用倾斜的 Orbit 视角，原始雷达点显示可在 Displays 中自行勾选。
- 动态障碍 `obstacles`：按用户最新要求，与当前 Gazebo 动态模型统一为蓝色 3D 圆柱（RGBA `[0.12,0.42,0.95,1]`，高 1 m），叠加视频中的红色中心点、粗红速度箭头，以及红色未来预测线、95% 协方差椭圆、`DYN <id> <速度> m/s` 标签。位置和半径仍取自雷达估计。箭头长度为速度乘以 2 秒的显示比例；预测使用估计器的 CV 模型、`forecast_dt` 和 `acceleration_std`，默认 20 步，每 5 步画一个椭圆。椭圆表示二维位置高斯分布的联合 95% 置信区域（χ²₂=5.991464547），不是障碍外形或碰撞安全边界。
- 静态圆柱 `static_track_estimates`：与当前 Gazebo 静态圆柱一致的橙色圆柱、`STATIC <id>` 标签，不绘制速度箭头或动态预测。分类完全沿用感知消息，不按真值或显示端速度阈值重新分类。圆柱显示高 1 m，半径仍来自雷达估计。
- 雷达墙段 `world_raw_obstacles.segments`：高亮橙黄色粗线。随雷达位置移动的细黄圈半径为 6 m，表示动态 ROI，而非 12 m 雷达最大量程。
- 终点：亮绿色双环标靶、十字和 `GOAL` 文字；启动坐标与控制场景一致，后续读取 `/goal_pose`，只接受与控制器目标坐标系一致的目标。
- 小车未来 2 秒轨迹：`Robot MPC forecast 2 s` 显示 `/sa_srm_mpc/predicted_path` 的亮绿色粗线，宽 0.075 m，绘制在地面上方 z=0.18 m，避免被地面遮住。当前 MPC 为 20 步、每步 0.1 秒，话题包含起点及未来 20 个预测点，随新采纳的计划更新；它是预测计划，不表示未来两秒已经承诺执行。蓝色线仍是实际已行驶轨迹，红色线和椭圆属于障碍物预测。这个显示修正不改变 MPC 求解、轨迹 XY 或控制指令；此前已保存的视频不做覆盖。

**MPC cost 分项**：原来的 `SRM sum` 已替换为小车旁的黄色多行文字（RViz 显示项 `MPC cost breakdown`），字体高0.24m：

| 显示项 | 对应目标函数 |
|---|---|
| `Goal` | 预测时域内目标距离平方项，含目标权重 |
| `Control` | 控制输入惩罚与控制变化惩罚之和，含R、D权重 |
| `Risk (weighted)` | 已乘风险权重的SRM风险项 |
| `Slack` | 动态与静态松弛平方惩罚之和，含松弛权重 |
| `TOTAL` | 上面四项之和 |

数值取自最终被采纳计划的原有求值结果，包含修复/兜底后的结果，不另算随机风险样本，不改变目标函数、约束或权重。无有效更新0.4秒后文字过期；零值正常显示。原 `/sa_srm_mpc/risk_marker` 话题与Marker ID继续复用，原文字会被直接替换。重启场景脚本即可加载；既有历史录像中的 `SRM sum` 保持原样。

静态背景直接调用外部 `dynamic_obstacles_sim/static_map`，显式传入本项目 `scene1.txt`（与 Research 和 algorithms_ws 中的文件相同）。本项目 `exploration_visualizer` 是继承外部同名节点的薄适配层，复用栅格生成墙体和已行驶轨迹的原实现，将上游墙格按高度等分为五段色带（默认每段 1 m）、铺满淡蓝地面，并处理里程计位置的 TF 转换以及时钟回退时的轨迹清理。色带使用 `scene1` 已有视觉配色常量，不读取 Gazebo 运行数据。默认 `obstacle_height=5.0`、`show_navigation_graph=false`；可显式传入其他 `obstacle_height`。当前外部版本没有导航图功能，适配层显式声明此关闭参数。没有复制或修改外部工作空间。

静态背景 `/map` 重映射至 `/sa_srm_mpc/visualization/static_map`，供可视化使用；纯只读节点 `lidar_perception_visualizer` 不读取背景地图、Gazebo 服务、`model_states` 或障碍物真值。它订阅 `/sa_srm_mpc/perception/scene`、`/sa_srm_mpc/perception/world_raw_obstacles`、目标及 TF，只发布 `/sa_srm_mpc/visualization/perception` 的 `MarkerArray`。失效、超时、消失和动态/静态切换会删除旧标记；停止接收数据后也会按稳态计时清理，防止仿真暂停时显示旧感知。

查看脚本沿用原仿真控制所用的 `/ground_truth/odom` 作为**车体自身位置**的轨迹来源；该话题没有进入感知可视化节点，也不用于生成任何障碍物。接入编码器里程计时可改为 `/odom`，适配层会按 TF 转为地图坐标。`demo_rectangular` 使用不同房间，脚本关闭 `scene1` 背景以避免叠错地图。

## 挂接已有运行

已有仿真运行时，仅启动显示，不启动 Gazebo、感知算法或控制器（终端须使用与该运行相同的 ROS 域）：

```bash
ros2 launch sa_srm_mpc_gazebo lidar_visualization.launch.py \
  odom_topic:=/ground_truth/odom goal_x:=0.0 goal_y:=4.0
```

编码器部署使用 `odom_topic:=/odom use_sim_time:=false`；如果控制器目标在 `odom`，还需设置 `goal_frame:=odom`，并提供 `world → odom` 的正确 TF。若没有全局地图定位，使用 `fixed_frame:=odom goal_frame:=odom show_static_map:=false`。`sensor_frame` 默认 `VLP_16`，实车应设置实际雷达坐标系。可用 `rviz:=false` 只启动显示发布节点。关闭该入口启动的 RViz 会结束本组可视化进程。

到达后可在 RViz 工具栏点 **2D Goal Pose**，在同一可通行走廊中拖出新目标，绿色标靶随之更新。该工具使用 RViz 的 Fixed Frame；应使其与控制器目标坐标系一致，控制器和显示端都会忽略其他坐标系的目标。控制器是局部避障，目标不要隔着实体墙或要求跨房间全局规划。也可 Ctrl+C 后重新启动，恢复默认初始状态。

关闭 RViz 或在启动终端按 Ctrl+C，会停止并清理本轮的进程组。仅关闭 Gazebo 图形窗口不一定停止后台世界；仍应通过脚本终端结束本轮。

## 端口与日志

参数对比时可通过 `SA_VIEW_MPC_ROOT` 指定独立配置/代码根目录，通过 `SA_VIEW_SPEED_LIMIT` 指定本轮速度上限，均无需重编译。启动日志会打印配置根目录，控制器还会打印实际配置 SHA-256。档位与实测对比见[2026-11-28 参数实验](../../results/52_parameter_comparison_20261128/README.md)。不设置这两个变量时保持正式基线；不应仅因转向更平滑就采用尚未通过到达和间隙验证的档位。

优先使用隔离 ROS 域 230、Gazebo 端口 11473。端口被占用或仍在等待释放时，自动从 11473..11572 中选择空闲端口；ROS 域已有 DDS 参与者或其他查看会话时，自动从 230、229、228、232 中选择空闲域。自动选择不使用原实验默认域 231/端口 11451，不会停止已有进程。会话锁防止同时启动的查看脚本选到同一域或同一端口，终端打印实际选择。

仍可自行固定域和端口；显式指定的值若被占用会提示错误，不会擅自改变。取消相应环境变量即可恢复自动选择：

```bash
SA_VIEW_ROS_DOMAIN=229 SA_VIEW_GAZEBO_PORT=11474 \
  bash tools/view_gazebo_scene.sh mixed
```

启动终端会打印日志目录，位于 `runtime_ros/log/scene_view_<场景>_*/`。检查 `gazebo_launch.log`、`rviz.log` 和 `controller.jsonl`。缺少 overlay 时按根 README 先构建；若 GUI 未打开，先确认在有 DISPLAY/Wayland 的桌面终端运行。

查看入口使用原仿真定位与租约插件。上一轮 `realistic_wall.launch.py` 裸轮编码器夹具的失败记录保留为定位问题证据，不计入这里的已通过场景。

## 四场景录像

**dual追加重录**：[三次独立录像与结果](../../results/61_dual_rerecord_videos_20261201/README.md)，保持2秒、0.28m/s；第1、3次无规划拒收，第2次出现负间隙并标为异常，不能计作成功演示。用户弃用的60号批次不混入本组。

**2026-12-01重录**：[当前58版汇报视频](../../results/59_rviz_report_videos_20261201/README.md)包含四个正式场景（2秒、0.28m/s）、crossing时域对照两段（2秒/3秒、0.40m/s）及并排视频，附完整日志、实际指标和图例。本次6轮均安全到达；3秒对照仍有侧向回绕，应按实际录像解释，不能直接沿用“延长到3秒就一定从后方绕过”的推断。

四个动态场景的 Gazebo + RViz 同屏运动视频、到达记录及录制复现方式见[录像目录](../../results/48_scene_videos_20261127/README.md)。采用 Gazebo 背景加 RViz 浮动小窗，保留完整小车和障碍物。

当前配色和雷达感知标记的 **RViz 单窗口录像**见[四场景 RViz 录像](../../results/50_rviz_videos_20261127/README.md)：`crossing`、`mixed`、`dual`、`occlusion` 分别保存为 MP4，均录到到达终点，1280×960、20 fps。录制脚本为 `tools/scene_video/record_rviz_scenes.py`。

四段 MP4 集中位于 `results/50_rviz_videos_20261127/videos/`；同目录的[RViz画面图例与含义说明](../../results/50_rviz_videos_20261127/videos/RViz画面图例与含义说明.md)解释圆柱颜色、目标编号、雷达估计速度、红色箭头与 95% 椭圆、历史轨迹、感知范围及 `SRM sum`。
