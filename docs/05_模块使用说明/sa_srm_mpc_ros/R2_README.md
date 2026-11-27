> 阶段说明：以下保留该适配阶段的实现与实验边界。当前使用入口见[项目首页](../../../README.md)、[项目状态](../../PROJECT_STATUS.md)和[Gazebo 操作说明](../sa_srm_mpc_gazebo/README.md)。

# R2 单障碍物预测（实验性）

## 数据流和限制

Gazebo Classic 的 state 插件以 100 Hz 发布 `/gazebo/model_states`（`gazebo_msgs/ModelStates`，世界坐标，消息没有 header）。节点按模型名 `dynamic_cylinder_00` 选出位置，默认最多每 0.1 s 取一帧，以回调时 ROS 仿真时钟作为近似时间戳；该时间不是真正的物理状态采样时间，回调延迟和 `/clock` 分辨率会引入误差。设 `use_sim_time:=true` 并保证 Gazebo 发布 `/clock`。不使用 ModelStates 的 twist。现有障碍物程序通过 `/gazebo/set_entity_state` 控制圆柱，默认运动更新 10 Hz；其 `/dynamic_obstacles/poses` 是控制程序的内部位置而非 Gazebo 测量，也没有逐项 ID，因此这里没有使用。

真值位置加独立高斯噪声（默认每轴标准差 0.15 m，seed 20261028）形成**位置观测**。Stage 2 先验为零速度、协方差 diag(4,4,1,1)；适配器根据实际正时间间隔设置 Stage 2 的 A、Q，调用原有 KalmanFilter 预测/更新，再用 ObstaclePredictor 按 0.1 s、20 步预测。Q 为逐步独立随机加速度模型，默认标准差 0.05 m/s²。发布 `~/estimate`（`nav_msgs/Odometry`，child_frame_id 为模型名，位置和线速度各自的 xy 协方差有效）和 `~/trajectory`（`nav_msgs/Path`，各点有未来仿真时间）；输出仅供观察，不连接控制器。

`loss_start`、`loss_end` 是仿真时间的半开区间：在此区间抑制观测更新，仍用收到的真值记录评估，滤波器只预测。超过 `max_gap`（默认 2 s）后停止沿用旧状态；恢复观测时以零速度重新初始化。重复/倒退时间不进入滤波器；仿真时钟重置后应重启节点。若模型状态话题整体中断，节点不主动发布外推结果，消费者必须检查消息时间；本阶段无独立有效性话题。单个节点只跟踪一个明确模型名，多障碍物和数据关联尚未验证。

## 运行

将两个包放在已有 ROS 2 工作区构建并 source overlay 后，例如：

```bash
ros2 run sa_srm_mpc_ros obstacle_prediction --ros-args \
  -p stage2_root:=/绝对路径/SA_SRM_MPC -p use_sim_time:=true \
  -p model_name:=dynamic_cylinder_00 -p trace_path:=/tmp/r2_trace.jsonl
```

项目根目录必须在该节点的机器上；Stage 2 算法从此目录加载，避免复制算法。`trace_path` 已存在时会覆盖。每条 JSONL 含真值、观测（丢失时 null）、估计四维状态及协方差、20 步预测、时间、坐标系、ID 和丢失标记。预测真值只在离线评分时访问；不使用未来真值更新滤波器。

可在隔离 ROS 域和 Gazebo master 下启动 `dynamic_obstacles_empty.world`，加载 `libgazebo_ros_init.so` 和 `libgazebo_ros_factory.so`，然后运行：

```bash
PYTHONPATH="$PWD:$PWD/sa_srm_mpc_ros:$PYTHONPATH" python3 sa_srm_mpc_ros/tools/r2_gazebo_experiment.py --root "$PWD" --output /tmp/r2_results
```

实验脚本自行生成一个无碰撞静态圆柱，并通过 Gazebo 服务设置世界坐标，分段指定 0.4、0.8 m/s；这用于受控预测验证，不代表物理动力学或真实传感器。不要在已有生产场景运行：脚本会创建和移动名为 `dynamic_cylinder_00` 的模型。实验产生 `trace.jsonl` 和 `metrics.json`；位置 RMSE 是二维欧氏误差的均方根，2 秒预测误差以预测时刻之后的实际 Gazebo 位置线性插值评分。各预测必须有未来真值才计分。

## 2026-11-18 实测及适用范围

记录见 `results/06_R2_Gazebo/`，模拟时间 25 s，249 帧，平均 10 Hz。默认参数和单次种子；不确定性、延迟和故障覆盖尚不足以作为控制安全保证。

| 测试时间（相对开始） | 数量 | 观测 RMSE m | KF 位置 RMSE m | 2 秒预测 RMSE m |
|---|---:|---:|---:|---:|
| 匀速 3–8 s | 50 | 0.2248 | 0.0661 | 0.2602 |
| 变速后 8–16 s | 80 | 0.2245 | 0.1696 | 0.5395 |
| 丢失 17–18 s | 10 | 无观测 | 0.0530 | 0.0774 |

3–8 s 的两秒预测评分包含预测未来跨越 8 s 速度突变的样本，因此不是纯匀速预测指标。仅取 3–6 s 时 30 个纯匀速预测的两秒 RMSE 为 0.1254 m。Stage 2 原报告默认单次纯 Python 匀速实验在 t≥3 s 的观测、KF 位置和两秒预测 RMSE 分别为 0.21546、0.05462、0.08807 m。R2 轨迹、采样、起始位置和预测样本区间不同，此对比只供量级参考，并非同数据回归。变速预测误差反映 CV 模型适应滞后，不能据此声称预测在任意运动下可靠。

测试：适配器及原 Stage 2 相关测试 40 项通过。Gazebo 运行发生在增加长缺测重新初始化逻辑之前；当次最大缺测为 1 秒，未触发该逻辑，新逻辑由单元测试覆盖。Gazebo 只验证了单障碍物，尚未定义 R2 的定量验收阈值、重复随机种子、真实传感器以及多障碍物验证。因此可进入下一阶段的接口联调准备，但不应作为动态避障闭环或正式验收通过依据。R1 的最终四场景复测和运动中故障停车验收仍未完成。

### 2026-11-18 有效性接口更新

节点新增私有话题 `~/status`（`std_msgs/String` JSON），含 `id`、`frame`、`stamp`、`epoch`、`last_observation_stamp`、`source_stamp`、`stamp_basis`、`mode`、`valid`、`valid_until`。Gazebo `ModelStates` 不含源时间戳，所以 `source_stamp` 始终为 null，观测时间是 ROS 时钟的消息接收时间，不能当成精确源采样时间。仿真时钟回跳时重置滤波器并递增 epoch；消费者必须丢弃旧 epoch 数据。

默认从最近观测起 0.3 s 内的估计可用，缺测期间状态为 `coasting`；超过时状态为 `stale`，不再发布轨迹/估计。每条可用状态的 `valid_until` 不晚于当前状态时间加 0.2 s 和最近观测加 0.3 s 中较早者，使用同一 ROS 仿真时钟。话题完全中断或时钟停顿时不会有新状态，**消费者必须同时检查该截止时间和本地单调钟的接收超时**，不能仅凭最后一条 `valid=true` 使用旧数据。3 秒缺测超过 2 秒 `max_gap` 后滤波器会重置；重新获得位置后从零速度先验重新初始化。以上 0.3/0.2 s 是实验接口阈值，不是动态避障安全认证。
