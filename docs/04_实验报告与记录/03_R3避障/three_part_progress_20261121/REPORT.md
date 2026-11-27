# 三部分工作进展与验证（2026-11-21）

## 当前结论

三部分均有实现或试验进展，但**未达到截图列出的全部完成标准**。特别是未验证 Gazebo 实体碰撞、静动混合场景到达目标与 100 ms 峰值预算，也没有得到能支持自适应 θ 优势的统计证据。

## 1. 交互演示

- 提供 `r3_demo.launch.py`、RViz 配置，复用原有 `algorithms_ws` 圆柱 SDF；`--physical-collision` 选项生成半径 0.2 m 的运动学碰撞圆柱，原脚本默认的历史无碰撞模型不变。运动学模型通过 Gazebo 的 `SetEntityState` 驱动，不能把模型存在碰撞几何等同于已经验证碰撞接触响应。
- `/goal_pose` 接收 `world` 坐标，改变目标时停止旧命令、递增目标版本并拒绝旧目标结果；发布 MPC 预测路径、SRM 求和文本和障碍物预测的二维高斯 95% 置信椭圆。椭圆表示模型预测分布，不是对实际位置必然覆盖的保证。
- 本机隔离 Gazebo/RViz 启动烟测期间机器人成功生成，控制器进入 active；从三个话题采集到消息，向 `/goal_pose` 发送目标。证据在 `results/21_demo_smoke_20261121/`。没有完成整段实体绕行验收、接触测试或 GUI 人工点选验证。

构建及启动示例（需有 ROS Humble、Gazebo Classic 和 `algorithms_ws` 的已构建依赖，使用独立 ROS 域与 Gazebo 端口）：

```bash
cd /home/changes/科研/SA_SRM_MPC
source /opt/ros/humble/setup.bash
source /home/changes/科研/algorithms_ws/install/setup.bash
colcon --log-base /tmp/sa_requested_log build --base-paths sa_srm_mpc_ros sa_srm_mpc_gazebo --build-base /tmp/sa_requested_build --install-base /tmp/sa_requested_install
source /tmp/sa_requested_install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=230 GAZEBO_MASTER_URI=http://127.0.0.1:11445
ros2 launch sa_srm_mpc_gazebo r3_demo.launch.py stage1_root:="$PWD"
```

RViz 的目标坐标系必须为 `world`。此演示默认允许仿真车轮运动，只在隔离 Gazebo 使用。可选 `trace_path:=/tmp/r3_demo_trace.jsonl` 记录目标更新和控制状态。

## 2. 静态障碍

- `IntegratedSolver.solve(..., static_obstacles=[[x,y,r], ...])` 增加圆形静态障碍硬约束，涵盖每个 Euler 线段的最近点，并提供解析 Jacobian；无协方差缓冲，也无静态松弛变量。参数非法时拒绝。
- ROS 集成配置可选 `static_obstacles`，worker 规划与旧计划剩余段复核都会使用相同的静态圆。默认无静态障碍。模型中的圆必须由使用者确保与 Gazebo 实体、坐标系、尺寸一致；当前没有自动同步地图和模型，不能用于未知静态环境。
- 混合离线试跑：1 静态圆 + 1 匀速动态圆，150 步，无观测到几何碰撞，静态表面最小间隙 0.100 m；但未到达，最终距离 0.548 m；最大求解 595 ms，2 次超过 100 ms。结果保存在 `results/21_static_mixed_pilot_20261121/`，使用 `python3 tools/static_mixed_pilot.py --output 新目录` 重复。理想运动模型中的结果不能代替 Gazebo 测试。
- 随后单独复跑同一配置仍未到达，最大求解 605 ms，3 次超过 100 ms，数据在 `results/21_static_mixed_isolated_20261121/`；不支持把首次超时简单归因于与测试并行运行。
- 未完成：Gazebo 混合场景闭环、实体碰撞接触检查、走廊墙体局部几何建模和 100 ms 峰值验收。

## 3. 风险机制对照

支持固定 θ（例如 `risk.fixed_theta: 0` 或 `2`），默认仍是自适应 θ；设置 `risk.weight: 0` 可研究无 SRM 项。`tools/risk_policy_pilot.py` 在同一场景、同一观测及采样种子比较 θ=0、固定 θ=2 与自适应 θ，记录距离、控制变化、耗时和 θ。

首轮 `results/21_theta_pilot_20261121/` 只有 1 个种子、两档固定观测噪声、单个匀速障碍，每组 100 步。6 次均在步数上限结束而未到达，无碰撞；低噪声 3 策略最小表面间距 0.748、0.764、0.751 m，高噪声分别 0.683、0.711、0.698 m。自适应 θ 的变化和三策略的不同输出得到初步检查，但这些数字**不能证明自适应 θ 更优**，也不是截图要求的 Gazebo 消融验收。

未完成：3–5 个障碍、变速/变向、动态噪声或短时遮挡、多种子配对试验、碰撞率和到达时间的统计，以及实体 Gazebo 对照。不同条件必须共享同一实际障碍轨迹、观测噪声和风险采样，并在对照中保留预测和安全约束。

## 验证

使用 ROS 环境和源码 `PYTHONPATH` 的 Python 回归 340 项通过，SciPy 产生一条既有边界裁剪警告；两个 ROS 包构建通过。上述结果不证明物理闭环安全。代码与实测仍需围绕实时峰值、动态交互目标和静态地图一致性继续验证。
