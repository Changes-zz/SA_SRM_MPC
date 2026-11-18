# 普通 MPC → ROS 2 Humble + Gazebo Classic 最小闭环设计

日期：2026-11-13。**本文件是只读调查和后续实施方案，不表示 ROS 接口或 Gazebo 闭环已经实现、运行或验收。** 本轮没有启动 Gazebo、构建 ROS 包、修改 ROS 源码或向机器人发布指令。性能优化候选未通过数值门槛，已恢复原代码，详见 [性能报告](../03_项目验收与性能/PERFORMANCE_OPTIMIZATION_REPORT_20261113.md)。

## 1. 当前 Python 控制系统

| 目录/入口 | 已实现职责 | 接入时的边界 |
|---|---|---|
| `main.py`、`environment/` | Stage 1 固定步长离线仿真、机器人和目标到达判断 | ROS 接入时用里程计反馈替代 `Robot.apply()`，不能在 Gazebo 之外再独立推进一份机器人真状态 |
| `mpc/` | 普通 Goal-Oriented MPC、输入/速度约束、warm start、失败制动 | 初次接入调用原 `MPCSolver.solve(state, goal, previous_control)`，不引入风险模块 |
| `prediction/` | 标准 KF、Joseph 更新、未来均值及协方差传播 | 将来接入带原始时间戳和稳定 ID 的位置观测，保持位置观测接口 |
| `risk/` | Random Loss、Adaptive θ、谱权重、固定 Monte Carlo 上下文 | 将来每次优化只准备一次上下文，候选轨迹内不重采样 |
| `integration/` | KF→风险→动态安全约束与 Slack→SLSQP→离线执行 | 后续替换离线执行边界，保留算法核心；同步 `solve()` 放入独立进程 |
| `final_validation/`、`tests/` | 数值核查、对照实验、167 项现有测试 | 继续保留纯 Python 回归，不把 Gazebo 的物理误差混入原数值验收 |

机器人状态为 `s=[x,y,ψ,v]`，控制为 `u=[a,ω]`，单位为 m、rad、m/s、m/s²、rad/s。离散模型原样保留：

\[
x_{k+1}=x_k+v_k\cos\psi_k\Delta t,\quad
y_{k+1}=y_k+v_k\sin\psi_k\Delta t,
\]
\[
\psi_{k+1}=\psi_k+\omega_k\Delta t,\qquad
v_{k+1}=v_k+a_k\Delta t.
\]

原配置 `dt=0.1 s`、`N=20`，速度 `[0,1]`、加速度 `[-1,1]`、角速度 `[-1.5,1.5]`。`controls[0]` 才是当前候选执行控制。当前求解失败后的制动只是同步求解返回后的处理，没有命令有效期或独立控制时钟。

Stage 1 的计时从初始化种子之后开始，并不覆盖完整适配链路；集成算法的计时范围也不是 ROS 端到端延迟。后续必须在适配器外层另记输入接收、开始/结束求解、结果接收和实际发布时刻。

## 2. 可复用工程与已确认的静态接口

找到两个可复用工程：

1. `/home/changes/科研/ROS2_自主探索与动态避障_源码交接包_2026-10-21/ros2_ws/src/dynamic_obstacles_sim`
2. `/home/changes/科研/algorithms_ws/src/dynamic_obstacles_sim`

建议后续以第二个工程的**资源**为主要复用来源，交接包作为对照。第二个工程有后续 footprint/motion-safety 代码和历史验证记录；这不等于本轮重新验证了它。两处 `urdf/fael_jackal.urdf` 字节完全一致，SHA-256 为 `3116d868cecf22400e0fe79de4b9ae62f0ab4f3d70bb25d16e0c409f814b3c2d`。

检测到 `/opt/ros/humble`、`/usr/bin/gazebo`、Gazebo `11.10.2+dfsg-1`，`gazebo_ros/gazebo_plugins` 为 `3.9.0` Debian 构建，并找到所需 diff-drive、p3d、ray-sensor、state 插件共享库。`algorithms_ws` 有 build/install 目录，安装的 URDF 解析到对应源码。**这些是文件与软件包存在性证据，不是运行兼容性验收。**

当前终端的 `AMENT_PREFIX_PATH` 主要指向另一个 `dev_ws` 和 Humble，不含 `algorithms_ws`。后续需要在单独终端明确选择 overlay 并核对实际解析到的包路径，避免同名包混用。本轮没有 source/build/launch 该工程。

| 对象 | 静态调查结果 | 后续需要实际核对 |
|---|---|---|
| 底盘 | FAEL 改编 Jackal，四轮、两组差速轮对，`libgazebo_ros_diff_drive.so` | 打滑、转向响应、实测制动能力，不按理想 Unicycle 自动认定成立 |
| 尺寸 | 底盘碰撞盒 0.420×0.310×0.184 m；包含轮子的现有 footprint 0.458×0.41559 m，每侧 margin 0.03 m | padding 后外接圆约 0.351607 m，而 Python 风险默认机器人半径为 0.3 m，不能直接当作同一外形 |
| 驱动几何 | 轮间距 0.37559 m，轮直径 0.196 m，轮扭矩 20，轮加速度参数 4.0 | 轮加速度参数不等同于已测得的整车加速度或刹停上限 |
| 最终控制 | `/jackal/cmd_vel`，`geometry_msgs/msg/Twist`，使用 `linear.x` 和 `angular.z` | 不会直接订阅无命名空间 `/cmd_vel`；需要在新包显式配置目标话题 |
| 现有中间控制 | `path_follower`→`/navigation/raw_cmd_vel`→`safety_monitor`→`/jackal/cmd_vel` | MPC 不能与原跟踪器同时拥有最终控制权 |
| 真值里程计 | `/ground_truth/odom`，p3d，30 Hz，`frame_name=world`、`body_name=base_link`、噪声 0 | 适合作为第一阶段调试反馈，不是轮式里程计或真机定位精度证明 |
| 驱动里程计 | 预期 `/jackal/odom`，`publish_odom=true`，`odometry_frame=odom` | 本地 URDF 没有明确指定 `odometry_source`；上游 3.9.0 默认是 WORLD，**不能直接称作编码器里程计** |
| TF | 驱动 `publish_odom_tf=false`；现有 mapper 由真值里程计发布 `world→base_link`；robot_state_publisher 管机器人模型树 | 停用 mapper 后要安排唯一的位姿 TF 发布者；不能凭空假设 `map=odom=world` |
| 激光 | `/jackal/velodyne/scan`，LaserScan，`VLP_16`，10 Hz；360 射线、0.30–12 m | 是单层二维 ray 激光，并非真正 16 线三维点云 |
| 时钟/物理 | gazebo_ros 启动加载 init/factory；相关节点配置 `use_sim_time=true`；world 步长 0.001 s、期望 real_time_factor=1 | `/clock` 频率、实际 RTF、暂停/重置行为须运行时验证，配置为 1 不代表实际达到 1 |
| 动态障碍物 | 可生成 7 个半径 0.32 m、高 1.6 m 的运动学圆柱；10 Hz 异步 SetEntityState；有碰撞体 | Python 默认障碍物半径 0.3 m 不同；真实执行延迟与接触行为仍要测量 |

上游 3.9.0 diff-drive 明确从 `Twist.linear.x/angular.z` 取目标速度，并默认使用 WORLD odometry；当前插件代码中没有把命令 TTL 作为这种接口的自动保障。[diff-drive 3.9.0 源码](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.9.0/gazebo_plugins/src/gazebo_ros_diff_drive.cpp)。

模型 mesh 的本地 README 记录来源为 FAEL 的 Jackal 模型及 BSD 许可声明；复用资源时继续保留原有说明。它不是待选真机底盘的标定模型。

## 3. 现有动态障碍物和安全链的不足

`dynamic_obstacles.py` 向 `/dynamic_obstacles/poses` 发布 `PoseArray(world)`，经 `/gazebo/set_entity_state` 服务设置运动学圆柱；圆柱在随机目标之间近似匀速运动，到达目标后会换方向，**并非全程匀速**。

`/planning/perceived_obstacles` 是基于真值位置、感知距离和地图遮挡筛选的结果，不是从激光点云独立检测得到的目标。节点用发布时刻给结果重新打时间戳，没有保留原始观测的完整寿命；`PoseArray` 也没有稳定目标 ID。可见目标集合改变时，不能用数组下标直接维持多障碍物 KF 身份。地图未准备好时还可能输出空可见集合，不能等同于确认没有障碍物。

用于未来 KF 验证的第一组 Gazebo 障碍物应为一个已知 ID、受控匀速的圆柱，仅给滤波器位置观测；仿真真值速度只作离线评估。现有圆柱可复用生成/外形/移动服务，但其随机换目标运动和零噪真值位置不能直接冒充 Stage 2 的受控实验。

现有 `safety_monitor.py` 是独立 ROS 节点，20 Hz 检查最后接收命令是否超过 0.30 s，近障碍物中心距离阈值为 0.78 m。它有停车价值，但不是完整 MPC 安全监督器：

- 输入是无 Header 的 Twist；收到重复发布的过期计划，也会刷新命令接收时间。
- 没有求解请求时间、状态基准时间、计划序号和原始有效期。
- 没有完整的里程计/障碍物新鲜度、NaN、时钟回跳和状态一致性检查。
- timer 和超时使用节点 ROS 时钟，仿真暂停时不能替代持续运行的 steady-clock watchdog。
- 不含对静态障碍物的完整碰撞约束，也不能保证底层进程崩溃后的自动刹停。

因此未来独立启动的新安全监督器可以参考旧节点逻辑，但不能把旧节点未修改复用后就宣称已经覆盖这些故障。

## 4. 最小普通 MPC 闭环架构

后续新建独立 `sa_srm_mpc_ros` 适配包，初次只复用现有 URDF、mesh、空 world 和 Gazebo 插件。原 ROS 导航工程不需要被重构；在新启动文件中不启动旧 `planner_server/path_follower/frontier_explorer/safety_monitor` 的控制链，避免重复控制源。

不能简单使用原统一 launch 再把新 MPC 加进去：`robot=true` 会连带启动旧导航栈，`robot=false` 又会跳过机器人生成。建议新最小 launch 单独包含 `gazebo_ros/gazebo.launch.py`，使用现有 `dynamic_obstacles_empty.world`，然后启动 robot_state_publisher、spawn_entity、状态适配器、独立求解 worker 和安全监督器；先不启用动态障碍物、建图或全局规划。

```mermaid
flowchart LR
    G[Gazebo Jackal] -->|ground_truth/odom| S[状态适配器]
    T[带坐标系和版本的固定目标] --> R[规划请求器：名义 10 Hz]
    S --> R
    R -->|有界 latest-only 队列| W[独立进程：原 Stage 1 MPC]
    W -->|带时间戳与序号的计划| M[非阻塞结果邮箱]
    M --> C[独立安全监督器：20 Hz]
    S --> C
    C -->|唯一发布者：jackal/cmd_vel| G
    L[测距/急停输入] --> C
    K[steady watchdog + ROS clock epoch] --> C
```

第一阶段订阅真值里程计、固定目标和 `/clock`，发布控制状态、实际命令及 `nav_msgs/Path` 预测轨迹供 RViz 显示。纯 Python MPC 在 worker 中运行，ROS 进程不直接 import/执行长时间优化回调。原工程尚无标准 Python 安装包，原型可给 worker 明确、可校验哈希的项目根路径；后续再单独处理核心库打包，避免当前多 overlay/venv 环境造成隐式版本选择。

没有 mapper 时，若 RViz 需要模型定位，应由一个轻量状态 TF 适配器发布 `world→base_link`；机器人内部固定 TF 使用原 robot_state_publisher。先统一在 `world` 中设置目标和预测，后续切到真机 `odom/map` 时显式转换并保持唯一 TF 权威来源。

### 状态提取

`x,y` 来自 pose，`ψ` 来自归一化四元数并保持连续角度；不能把异常四元数当作 0 朝向。速度必须明确来源：

- 初期优先用相邻真值 pose 和原始仿真时间求世界速度，再投影到车体前向：`v = cos(ψ)·vx_world + sin(ψ)·vy_world`；不取非负速度模长掩盖倒退。
- 若直接读取 p3d twist，要按插件实际语义做上述世界到车体转换。标准 Odometry 要求 twist 使用 child frame，但该版本 p3d 在 world 配置中实际填入 WorldLinearVel，不能只看 `child_frame_id` 就把 `linear.x` 当车体速度。[p3d 3.9.0 源码](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.9.0/gazebo_plugins/src/gazebo_ros_p3d.cpp)、[Odometry 定义](https://github.com/ros2/common_interfaces/blob/humble/nav_msgs/msg/Odometry.msg)。
- 后续只有确认 `/jackal/odom` 的真实来源和 twist 坐标后，才能切换到该接口；真机最终使用轮速/融合定位。
- 首个样本、重复/回跳时间、速度显著越界或测量失效时保持停止，不能静默截断观测状态以满足优化器输入检查。

## 5. `[a,ω]` 到 `/cmd_vel [v,ω]` 的适配

`Twist` 的 `linear.x` 是速度，不是加速度，不能直接发布 `a`。目标接口固定为 `linear.x=v_cmd`、`angular.z=ω_cmd`，其他分量为 0；内部加速度计划使用专门的带元数据结构，避免借用 Twist 的速度字段装加速度。[Twist 消息定义](https://github.com/ros2/common_interfaces/blob/humble/geometry_msgs/msg/Twist.msg)。

建议的初始方案是**只执行新鲜计划的第一个控制段，在独立 20 Hz 控制器内把加速度积分成速度斜坡**：

\[
v_{cmd,j}=\operatorname{clip}(v_{cmd,j-1}+a_0\delta t_j, v_{min},v_{max}),\qquad
\omega_{cmd,j}=\operatorname{clip}(\omega_0,\omega_{min},\omega_{max}).
\]

这里 `δt_j` 是实际、合法的 ROS 时间增量，名义为 0.05 s；不能在每个 20 Hz tick 都乘 0.1 s，否则会把加速度放大一倍。采纳新计划时用新鲜的实测速度校正积分起点，段内从上一条实际发送速度继续积分；不能每次发布都重新从旧规划状态积分。

跨越新计划接收或旧计划失效边界的 tick，要把区间拆开，只对新计划真正生效的部分使用新加速度，不把到达之前的整段 0.05 s 都算给它。计划失效后发布的是停止/制动指令，而不是继续积分原加速度。

纯积分单元测试例：当前前向速度 0.4 m/s，`a0=0.6 m/s²`，两个完整有效的 0.05 s 区间积分后应依次为约 0.43、0.46 m/s。它不表示迟到或到期后仍允许执行。若只做离散目标值转换，公式是 `v_target=clip(v_measured+a0·0.1)`，本例为 0.46；若立即发送并保持该值，产生的物理轨迹会与斜坡执行不同，不把二者混为同一验证模型。

**时间轴必须以规划状态的原始 epoch 为准：**第一控制段原定区间为 `[t_state,t_state+0.1)`。如果结果在该段内才返回，只在通过新鲜度/状态一致性检查后执行剩余有效时长；不能从接收时刻再续期 0.1 s，也不默认跳到旧计划的后续控制段。可用时长不足、状态不匹配或跨过有效期时丢弃结果并制动。

原预测模型 xy 使用旧速度的显式 Euler，Gazebo 中速度斜坡的连续运动不会与它逐步完全相同。即使直线情况下，一段恒加速度的连续位置与旧速度 Euler 的位置也相差 `0.5·a·dt²`。这是执行模型的离散误差，必须记录并验证，不能偷偷修改任务书模型，也不能承诺 Gazebo 轨迹与离线轨迹逐位相等。

`previous_control` 要来自最终执行边界：以最后实际发送速度段反算的 `a_eff_cmd=Δv_cmd/δt` 和最终发送 `ω_cmd` 为命令历史，包含限幅、制动和急停；另记里程计估计的实际加速度与角速度，二者不能混淆。反馈状态中的 `v` 始终使用测量值，不能让开环命令积分代替状态反馈。worker 必须收到已执行/已拒绝计划的确认，过期结果不得独自更新有效 warm start，回退后按原策略清除旧计划。

限速必须一致：当前 Python 上限 1 m/s、1.5 rad/s，而旧 ROS 跟踪器默认 0.5 m/s、0.7 rad/s，前进加速度 0.4、减速度 0.6。不能让 MPC 按更大范围规划后，只在输出端持续截断却仍宣称原计划被执行。未来独立 ROS 配置需在审批后使预测和执行限制一致；本轮不修改现有配置。四轮转向、侧滑和执行器延迟还需要实际测量，不能用接口转换消除。

## 6. 非阻塞调度与安全回退设计

### 进程与消息规则

- 规划请求器与安全监督器均不调用 `minimize()`，不等待 `future.result()`，不在控制 timer 中执行阻塞 join 或文件写入。
- SLSQP 在独立工作进程中运行，最多一个在解请求、一个最新待解状态；队列有界为 1，旧待解请求被新状态替换，避免积压后逐个执行过期结果。
- 用单调递增的 `plan_id`、`goal_revision`、`clock_epoch` 和 `state_stamp` 拒绝乱序结果；请求/返回均记录 steady 时间，跨机器时不能比较各自 monotonic epoch。
- 结果包含来源状态、原始时间戳、第一段有效区间、控制、可行性、原始 success/status、求解耗时。ROS 安全监督器是 `/jackal/cmd_vel` 唯一发布者。
- 主控制 timer 只读取已完成邮箱并执行常数规模检查，即使 worker 卡住也持续发布制动/零速。取消 Python Future 不会可靠中断 SLSQP；超长任务需由独立管理路径终止/重建进程，不能阻塞控制发布。

### 初始试验参数，尚未验收

| 参数 | 建议初始值 | 含义 |
|---|---:|---|
| 名义 MPC 请求周期 | 0.1 s ROS 时间 | 保留预测模型 `dt=0.1`、`N=20` |
| 底层发布周期 | 0.05 s，20 Hz | 与求解进程独立，steady 定时器触发，按有效 ROS 时间积分 |
| 第一控制段有效期 | 直到 `t_state+0.1 s` ROS 时间 | 不因重复转发续期 |
| 求解墙钟参考预算 | 100 ms steady 时间 | 超预算结果丢弃/诊断，不宣称当前算法一定能满足 |
| 原始状态允许年龄 | 初试 0.1 s ROS 时间 | 与控制段有效期一起检查 |
| 里程计失联阈值 | 初试 0.2 s ROS / 0.3 s steady | 两种时钟检查，暂停另设状态 |
| worker 超长运行管理阈值 | 初试 0.5 s steady | 异步终止/重建，不在 timer 中等待 |

状态一致性阈值先作为显式配置和日志项，必须通过小规模运动测试确定，不能用放宽阈值掩盖状态过期。以上数值是仿真初始选择，不是机器人安全认证值。

这个保守的首段有效期方案可能在迟到或控制 tick 边界频繁制动，尤其 Stage 1 有限差分求解耗时还未在 ROS 进程环境测量；不能保证照此启动就能顺畅到达。R0/R1 需先记录实际时间轴，再决定是否单独设计经过验证的延迟补偿或后续计划段执行策略，不能在实现时暗中续期。

### 故障与动作

| 故障 | 控制器行为 |
|---|---|
| 求解失败、异常、NaN、约束不满足、Slack/近端守卫拒绝 | 拒绝控制，记录原因，按已知可实现减速度逐步将前向速度降为 0，转向指令置 0，清除旧 warm start |
| 超时、状态过期、计划过期、goal/epoch 变化 | 即使 `raw.success=true` 也不采纳；有效期届满后进入制动，不持续执行旧速度 |
| 重复转发旧命令 | 看门狗检查原始计划 epoch/期限；不能用接收时刻刷新寿命 |
| worker 一直不返回 | 底层独立定时器继续制动/零速，后台管理重启 worker；晚到结果按 ID 丢弃 |
| 里程计或必要障碍物输入失效、非有限值 | 不把空/旧数据当作安全；禁止发出新的正向加速命令，进入停止状态 |
| 急停或安全范围内有障碍物 | 优先发布零速度请求并保持停止；物理刹停距离仍受执行器和地面限制 |
| `/clock` 暂停、未初始化、回跳或重置 | steady 监督仍运行，发布零指令并锁存；增大 epoch，清空计划/积分/KF/warm start，恢复后等待新观测和新计划 |
| 安全监督器/驱动本身崩溃 | 要求更底层的驱动 watchdog/硬件急停；现有 Gazebo diff-drive 接口不能据此承诺自动刹停 |

ROS 时间可停止或回跳，因此求解墙钟预算与失联 watchdog 用 steady clock，状态/预测的时间轴用 ROS `/clock`，不把二者相减。[ROS 2 Clock and Time 设计](https://design.ros2.org/articles/clock_and_time.html)。

正常减速可使用 `v_next=max(0,v_last-b_safe·δt)`，但 `b_safe` 必须依据实测保守设置。零指令也不是瞬时停车。后续停止距离评估至少覆盖反应距离 `v·τ`、刹车距离 `v²/(2b_safe)` 和障碍物接近量；这是外围监督器设计，不替换或暗改任务书的动态安全约束。

这个架构的目标是保证控制代码不等待 MPC 求解；Linux 调度、CPU 饱和、监督器崩溃及物理制动仍需要独立验证，不能把多进程本身描述为硬实时或全故障安全证明。

## 7. 完整 SA-SRM-MPC 的后续实施顺序

| 步骤 | 实施内容 | 进入下一步的门槛 |
|---|---|---|
| R0：接口与监督器 | 新适配包、状态解码、`a→v` 单元测试、带期限计划、独立 worker/监督器；先用假求解器 | 超时/卡死/乱序/过期/NaN/时钟回跳注入下，控制 timer 不中断且会停止；确认唯一发布者 |
| R1：普通 MPC | 复用 Jackal 和空场景，接入原 Stage 1，无动态障碍物，不启用旧导航控制器 | 少量直行、90°/180°初朝向及近目标测试；实际状态反馈、到达与停车达标；端到端时间及执行误差记录完整 |
| R2：KF 影子运行 | 单个受控匀速圆柱；带稳定 ID/原始时间戳的二维带噪位置观测；运行现有 KF，不影响控制 | 均值、Joseph 协方差、传播、估计误差、95%可视化和观测过期检查通过；真值只用于评估 |
| R3：风险影子运行 | 现有 Random Loss、θ、SRM、`M=64,N=20`、每解冻结样本；预测 epoch 对齐到决策时刻 | 同一保存输入与 Python 风险实现一致；无候选内重采样；元数据/半径与模型明确一致 |
| R4：动态约束与 Slack 影子验证 | 现有动态约束、Slack 惩罚、首步守卫、失败回退与 worker 时效检查一起接入，先只计算不接管近障碍物运动 | 独立检查约束、松弛、被拒绝原因、实际间距与延迟；失效时底层停止，不放行未验证计划 |
| R5：完整闭环小规模验收 | 在受控单障碍物安全场景启用完整集成控制；之后分别对 λ_R=0、固定 θ 作同输入对照 | 到达、实际间距、碰撞/接触、Slack、命令新鲜度、失败/超时、时延与刹停证据齐全；再决定是否扩展多障碍物 |
| R6：真机准备 | 选择底盘与算力、测量驱动响应/刹停、定位与感知接口、真实 watchdog/急停和低速边界测试 | 硬件及操作条件确定后单独验收；不能由 Gazebo 直接推定真机安全 |

R2–R4 的影子测试不让普通无避障 MPC 在碰撞航线上持续行驶；使用停车/受控无碰撞路径收集数据，直到安全约束和监督器通过才允许闭环动态交互。

接入时 KF 的观测时间、预测起点与当前机器人状态必须一致。迟到观测需要明确传播/丢弃策略，不能给旧障碍物预测重新打当前时间戳。Gazebo 圆柱换向会违反匀速假设，先验证受控匀速，再单独研究模型失配，不提前通过增大 Q 或改变风险公式掩盖。

## 8. 下一步具体任务与停止位置

建议下一次授权的工作仅为 **R0：创建独立 ROS 适配包和自动化故障注入测试**，验收消息/时间/速度转换/停止逻辑，先不改算法、不运行带障碍物 Gazebo 闭环。通过后再做 R1 的少量空场景运动。

R0 测试至少包含：两个 0.05 s tick 的加速度积分、速度限幅与实测反馈重置、不同朝向的世界速度投影、非零延迟的剩余有效区间、禁止重复续期、worker 延迟/挂起/崩溃、乱序 plan、状态失联、NaN、时钟暂停/重置、goal 变化以及安全指令覆盖后的 warm-start 同步。

后续实际启动时还需检查 ROS topic 类型、真实频率、QoS、TF 唯一权威、里程计速度坐标、`/clock` 和实际 RTF。此处都是**待执行验收项**，本轮没有运行这些测试。现有工程历史报告中“20 个 Gazebo 场景通过”只属于旧控制栈，不能挪作 SA-SRM-MPC 的 Gazebo 验收证据。

Gazebo Classic 已于 2025 年 1 月结束生命周期。本地模型适合低成本复用作过渡验证，但长期维护需要在独立阶段评估新版 Gazebo 迁移；本轮不混入迁移任务。[Gazebo Classic 官方说明](https://classic.gazebosim.org/)。

证据索引：

- `urdf/fael_jackal.urdf` 169–192 行：真值与驱动插件配置；两工程相同。
- `dynamic_obstacles_sim/simulation_launch.py` 137–208 行：机器人和旧控制栈绑定启动。
- `dynamic_obstacles_sim/incremental_mapper.py`：真值反馈和 `world→base_link`。
- `dynamic_obstacles_sim/dynamic_obstacles.py`：异步状态服务、目标切换、world PoseArray。
- `dynamic_obstacles_sim/dynamic_perception_node.py`：范围/遮挡筛选、当前时刻重发、无目标 ID。
- `dynamic_obstacles_sim/safety_monitor.py` 20–76 行：现有 20 Hz、0.30 s 超时及停车条件。
- `config/navigation.yaml`：现有 footprint、控制和安全参数。
- `results/performance_optimization_20261113/ros_inventory.json` 与 `ros_readonly_manifest.json`：路径、版本、资源哈希；最终只读一致性见交付检查。

本轮结束在方案阶段。没有自动执行 R0、Gazebo 集成或下一轮性能优化。
