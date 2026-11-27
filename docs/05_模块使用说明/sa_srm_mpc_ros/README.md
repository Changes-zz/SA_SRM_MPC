> 阶段说明：以下保留该适配阶段的实现与实验边界。当前使用入口见[项目首页](../../../README.md)、[项目状态](../../PROJECT_STATUS.md)和[Gazebo 操作说明](../sa_srm_mpc_gazebo/README.md)。

# SA-SRM-MPC ROS 2 适配：R0

本包是独立的 ROS 2 Humble Python 包。它接收 `/ground_truth/odom`，用子进程调用原 Stage 1 求解器，通过单一监督节点以稳态时钟 20 Hz 向 `/jackal/cmd_vel` 发布速度请求。R0 没有启动 Gazebo、机器人、旧导航栈，也没有进行机器人运动验证。

## 结构

```text
sa_srm_mpc_ros/
├── package.xml, setup.py, setup.cfg, resource/  # ament Python 包
├── launch/r0_adapter.launch.py                 # 只启动适配节点
├── sa_srm_mpc_ros/
│   ├── core.py                                 # 状态转换、时间与安全控制
│   ├── worker.py                               # 有界邮箱与求解子进程
│   └── node.py                                 # ROS 接口和唯一命令发布点
└── test/                                       # 离线故障注入和真实求解器接口测试
```

## 约束与实现

- 默认只接受 `world` → `base_link` 的里程计。前向速度使用两个原始时间戳的 pose 位移求世界速度，再按当前朝向投影；首帧、非有限数、异常四元数、重复时间戳、超长采样间隔、倒车或超出模型速度范围都会使状态失效。无静默裁剪。参数 `odom_topic`、`frame`、`child_frame` 可用于明确更改输入契约；没有实现 TF 坐标转换，不能靠更改名称代替坐标变换。
- 严格执行状态时间戳起始的首段 `[stamp, stamp + 0.1)`，求解完成时间不会延长寿命。新计划从收到时刻起积分；20 Hz tick 使用实际 ROS 时间间隔，速度和角速度使用原配置的界限。失效时发布零速请求并记录最后实际发送的速度变化，供下一次求解的 `previous_control` 使用；它是命令变化率，并非测量加速度。
- 里程计默认 ROS 时间有效期 0.1 s、稳态失联上限 0.3 s；求解从提交开始的预算为 0.1 s；ROS 时钟 0.2 s 无进展进入停止，恢复或回跳进入新 epoch，需要新状态和新计划。计划和状态一致性阈值分别为位置 0.15 m、航向 0.3 rad、速度 0.3 m/s。这些都是待实测的初始试验值，不是安全认证值。时钟恢复需要两个新的里程计样本。
- 最多一个正在求解，外加一个会被替换的待处理请求；结果邮箱也有界。独立管理线程在 0.5 s 后终止并重启卡住的 worker，ROS timer 不等待求解和进程回收。计划序号、目标版本、时钟 epoch、原始状态时间与提交墙钟共同决定是否采纳；失效观测会撤销在途结果。
- Stage 1 求解器会自行把成功解写入 warm start，但无法知道安全监督器是否实际采纳。R0 每个请求新建求解器，因而暂时禁用跨请求 warm start，避免被拒绝或安全覆盖的计划污染后续求解；算法及其原配置完全不变。这可能增加求解耗时。
- 固定目标启动时配置，坐标必须与里程计 frame 一致；R0 不提供运行时目标更新、TF 广播、预测 Path、碰撞检测、障碍物处理或急停硬件链。停止使用零 `Twist` 请求，实际减速由驱动/物理模型决定。监督器本身崩溃或机器失联需要独立的底层 watchdog；进程隔离不是硬实时或全故障安全保证。
- 唯一最终发布代码位于 `node.py`；适配 launch 不启动旧控制器。节点发现同话题其他发布者时清状态并发布零速。但 ROS 2 普通话题不提供强制独占，发现有延迟，也无法阻止外部节点发布；启动前必须停用旧 `path_follower` / `safety_monitor` 等发布者，并在 R1 实际检查图和驱动 watchdog。

## 构建和离线测试

在仓库根目录：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths sa_srm_mpc_ros
PYTHONPATH=sa_srm_mpc_ros python3 -m pytest -q sa_srm_mpc_ros/test
python3 -m pytest -q  # 原有 Stage 1–5 测试
```

`stage1_root` 必须指向带 `mpc/`、`settings.py` 和 `config.yaml` 的原项目根目录；启动时记录所加载配置文件 SHA-256，每次求解前检查配置未改变，防止模型与执行界限不一致。worker 只从该显式根路径加载原算法。应确保当前 Python 环境提供与 ROS Humble 兼容的 NumPy、SciPy、PyYAML。

## 将来运行适配器（当前轮不启动）

此 launch 只启动控制节点，不创建 Gazebo、机器人或 `/clock`；命令具有发布速度的能力，必须先隔离所有真实机器人及其他发布者，再在后续 R1 验收环境运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch sa_srm_mpc_ros r0_adapter.launch.py \
  stage1_root:="$(pwd)" goal_x:=5.0 goal_y:=3.0
```

没有推进的 `/clock` 与新鲜里程计时只请求零速。参数中的目标坐标为 `world` 下米制坐标。不要同时加载旧导航控制链；不要用已包含旧导航栈的统一 launch 启动本节点。

## R1 建议

先准备独立的空场景最小 Gazebo launch 和唯一 TF 权威，并检查资源、里程计坐标与速度、QoS、话题所有权、时钟和底层 watchdog；再测量 worker 冷启动和完整端到端时延及计划拒绝率。保守的首段有效期很可能导致频繁零速，若时延不满足，需先设计并验证延迟补偿或计划后续段的执行策略，不能延长旧计划时间戳。只有另行授权后才进行低速直行、不同初始航向和近目标的少量运动验证，并记录实际轨迹误差与制动行为。R1 不应被当作 R0 已完成 Gazebo 闭环的证据。
