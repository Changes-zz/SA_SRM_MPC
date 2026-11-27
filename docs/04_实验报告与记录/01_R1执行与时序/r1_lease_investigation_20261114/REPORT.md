# Gazebo R1 期限报警调查与零运动验收报告

日期：2026-11-14。结论：**R1 尚未通过，不能进入 R2；影子锁和零车轮目标保持启用。** 本轮没有进行 Gazebo 运动试验，也没有连接真实机器人。已完成报警追溯、实验性执行边界及多项零运动故障注入；这些结果不足以证明正在运动的机器人能及时制动。

## 原报警

[逐事件调查](INVESTIGATION.md)对应 `results/stage1_r1_optimization_20261114/d2_short/` 的原始记录。计划 48 的原始状态时间为 ROS 9.827 s，首段到期 9.927 s；控制器在其观察的 ROS 9.880 s / steady 1456.718486 s 发布非零指令，独立监视器在其 ROS 9.890 s / steady 1456.718957 s 收到。控制器在 ROS 9.920 s / steady 1456.758386 s 发布零速。旧记录没有监视器收到零速、报警精确时刻或 Gazebo 车轮执行确认。

所以根因不能唯一确定：独立监视器可能先收到新 `/clock` 后收到另一话题上的零速，也可能确有命令传输或驱动应用延迟。跨话题接收顺序不能作为全局事件顺序，发布成功不等于驱动接收，更不等于车辆已停止。原监视器未删除；新增边界事件审计组件已用于零速测试，但它尚未接入完整的运动实验自动停机链，不能单独证明新驱动链路的运动安全。

官方 [gazebo_ros_diff_drive 3.9.0 源码](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/3.9.0/gazebo_plugins/src/gazebo_ros_diff_drive.cpp)接收不含期限的 Twist 并保留目标；在其前面增加 ROS 转发器无法排除旧消息在驱动队列中迟到。

## 本轮修改

- `sa_srm_mpc_gazebo/`：独立的实验性 Gazebo Classic 驱动包，以 BSD 2-Clause 的官方 3.9.0 驱动为基础保留版权声明。复用原机器人和场景，不修改原 URDF 或已安装驱动。`lease_dry_run.launch.py` 强制零车轮目标；无 GUI，未获取运动截图。
- `include/sa_srm_mpc_gazebo/lease_gate.hpp`：接收同一条内部消息中的会话、epoch、目标版本、计划序号、原始状态时间、原始期限、速度、发送 ROS 时间和同机 steady 时间；验证期限固定为原状态时间加 100 ms，并验证单调时间传输期限。拒绝乱序、旧会话、NaN、越界和过期命令。时钟回跳或长暂停要求新 epoch 的零速握手。
- `src/lease_diff_drive.cpp`：在 Gazebo 物理更新、车轮目标调用处检查期限；在下一最大物理步可能跨越期限前停用，比较包含 1 ns 浮点余量。日志记录有序事件号、驱动接收时间、期限以及零车轮目标的 `SetParam` 返回值。事件通过 best-effort 发布，观察到序号缺口必须判定证据不足。
- `sa_srm_mpc_ros/sa_srm_mpc_ros/lease_protocol.py` 和 `node.py`：现有控制节点增加仅能编码零速的内部消息输出；对 Twist 和内部命令话题的竞争发布者均触发停用。`shadow_mode:=false` 仍被原锁拒绝。当前没有可用于运动的非零控制节点到驱动的完整链路。
- `sa_srm_mpc_ros/sa_srm_mpc_ros/experiment_process.py`：保留原审计逻辑，新增同源事件 `BoundaryAudit`，验证顺序、缺失、steady 时间、计划期限及零车轮目标接口返回值；四项零运动试验独立观察者均调用它，异常时脚本终止隔离试验。观察超时逻辑有单元测试，但尚未接入运动实验全流程。
- `sa_srm_mpc_gazebo/test/`：添加门控单元测试、独立边界观察、强制终止发送进程、真实 worker 暂停/控制节点终止、里程计转发中断等可复现实验。`sa_srm_mpc_ros/test/test_lease_protocol.py` 和 `test_ros_watchdog.py` 增加协议和竞争发布者测试。

单同机 steady 时钟假设、消息格式和调试说明见 [驱动包说明](../../../05_模块使用说明/sa_srm_mpc_gazebo/README.md)。100 ms 期限没有放宽；没有给旧计划重打状态时间。Stage 1–5 原始文件及配置未修改，[哈希复核](../../../../results/r1_lease_investigation_20261114/final_metrics.json)中列出的原始文件均与前次基线一致；解析梯度候选保留。

## 零运动安全试验

所有边界测试均为强制 dry-run，`wheel_enabled` 始终为 false；事件序号均无观察缺口。零车轮目标接口返回成功不代表车辆已完成物理制动。正常计划及两次发送进程崩溃的期限案例分别在截止前 1 ms 的 Gazebo 更新调用了零目标并获得成功返回；仅说明这几次测试在该配置的物理步上满足检查条件，不构成实时系统证明。

| 情况 | 证据与范围 |
|---|---|
| 正常期限、延迟非零、过期发送时间、旧序号、旧会话 | [驱动边界事件](../../../../results/r1_lease_investigation_20261114/final_dry_run_events.jsonl)通过；还包含有意伪造的 200 ms 发送延迟，因此不能把该组的平均传输时间作为正常性能。 |
| 延迟零速和乱序 | 门控 C++ 测试验证旧零速也使门控停止且不能重新启用；Gazebo 边界验证旧非零序号拒绝。尚未完成真实 DDS 跨话题乱序下的完整控制器故障验收。 |
| 时钟暂停与回跳 | [边界记录](../../../../results/r1_lease_investigation_20261114/final_dry_run_events.jsonl)中暂停恢复和 `/reset_simulation` 均撤销活动租约并调用零车轮目标；暂停时没有物理更新，恢复后首先进行检查。 |
| 发送进程终止和会话重启 | [记录](../../../../results/r1_lease_investigation_20261114/crash_boundary_events.jsonl)：两次真实 SIGKILL 测试发送进程后，驱动在期限前写入零目标；新会话须零速握手。不是实际 Gazebo 驱动进程崩溃和重启试验。 |
| worker 卡死、控制节点崩溃 | [记录](../../../../results/r1_lease_investigation_20261114/shadow_fault_events.jsonl)、[控制器 trace](../../../../results/r1_lease_investigation_20261114/shadow_fault_controller_trace.jsonl)：真实 worker 收到 SIGSTOP，500 ms worker 超时结果被拒绝；真实控制节点 SIGKILL 后至少 31 次车轮零目标调用获接受。全程影子模式，不能证明运动时的停车距离。 |
| 里程计失联 | [记录](../../../../results/r1_lease_investigation_20261114/odom_fault_events.jsonl)、[控制器 trace](../../../../results/r1_lease_investigation_20261114/odom_fault_controller_trace.jsonl)：真实 Gazebo 里程计转发中断后报告 `state stale`，随后至少 31 次零目标调用获接受。 |
| 求解失败、无效值、控制话题竞争 | 自动化测试覆盖失败、超时、NaN、消息顺序、两条话题竞争等；尚缺非零控制运行态的端到端故障注入。ROS 图发现是异步的，计数检查不等于 DDS 权限隔离。 |

零运动试验实测里程计最大平面速度约 **0.000084 m/s**，主要是静置仿真中的微小数值漂移；不是运动后停车性能。两个控制话题在零速影子观察时各有一个发布者；尚未验证权限隔离或动态竞争节点的全部情况。

## 测试与性能

- 构建：两个包 `colcon` 构建成功；Gazebo CMake 存在上游 `PkgConfig` 开发警告。
- 原 Stage 1–5 测试：**167 passed**，有两条 SciPy 边界裁剪警告。
- ROS 适配测试：**65 passed**；Gazebo 门控 CTest：**1/1 passed**，且强制启用断言。
- 最终影子样本 50 个求解结果，采纳 48 个；2 个因超时、计划过期等被拒绝。求解耗时平均/P95/P99 为 **7.61/8.27/8.42 ms**；请求到结果的端到端平均/P95/P99 为 **24.81/25.53/135.91 ms**，超过 100 ms 1 次。样本量小，仅为影子验证；不能替代运动性能。之前固定离线比较原始/解析候选平均为 139.68/11.43 ms，详见 [前次报告](../../04_算法性能与展示/stage1_r1_optimization_20261114/REPORT.md)。
- 110 个影子零速命令从发送时间到驱动接收的同机 steady 延迟平均/P95/P99 为 **0.156/0.251/0.280 ms**；这是零速元数据链路，不是车辆反应时间。[统计及逐文件数据](../../../../results/r1_lease_investigation_20261114/final_metrics.json)。
- 一次零运动连续回归在机器人生成前 Gazebo 服务以 255 退出，原因尚未确定，保留 [失败日志](../../../../results/r1_lease_investigation_20261114/shadow_fault_start_failure.log)；隔离不同端口及 ROS 域后相关故障试验重跑通过。此前一次测试订阅 `/clock` 的 QoS 不匹配，已改为 best effort，失败日志也保留。

## 未完成项与恢复步骤

1. 实现并审查**非零**控制器到租约驱动的原子命令编码，确保每次停止、切换、求解失败都即时发送带当前序号的零速，且原状态戳和 100 ms 期限端到端不变；当前协议编码器只能输出零速。
2. 将已在零运动测试中使用的 `BoundaryAudit` 接入运动实验独立进程和自动停机链，覆盖事件超时、实际 odom 停车与驱动进程故障；测试真实跨话题乱序、竞态与发布者冲突。当前 `Twist` 监视器仍保留但不能作最终安全证明。
3. 在不产生运动的条件下完成非零输入路径、驱动进程停止/重启、全部消息延迟与完整 worker/里程计故障组合的边界验证；明确无物理更新时、驱动异常和 `SetParam` 失败时的语义。需要可重复的隔离环境，并避免单机时钟假设被跨机部署破坏。
4. 只有全部安全验收通过后，才能在隔离空场景逐次执行 0.2 m、长直线、90°、180°、目标停车与运动故障停车，记录实际/预测轨迹及真实速度。当前这些场景均**未执行**，无到达误差、停车距离或运动截图，不能推断通过。

只有 R1 全部通过后才应制定复用现有 Stage 4 的后续集成计划；本轮不进入 R2。

## 复现零运动试验

下面的脚本会启动 Gazebo **服务端**，但插件与控制节点均强制零速；故障脚本仅向其启动的测试进程发送信号。输出会覆盖本目录对应的最终日志，若需保留原证据请先复制。

```bash
source /opt/ros/humble/setup.bash
source '/home/changes/科研/algorithms_ws/install/setup.bash'
colcon --log-base /tmp/sa_lease_log build \
  --base-paths sa_srm_mpc_gazebo sa_srm_mpc_ros \
  --build-base /tmp/sa_lease_build --install-base /tmp/sa_lease_install \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
ctest --test-dir /tmp/sa_lease_build/sa_srm_mpc_gazebo --output-on-failure
bash sa_srm_mpc_gazebo/test/run_dry_run.sh
bash sa_srm_mpc_gazebo/test/run_shadow.sh
bash sa_srm_mpc_gazebo/test/run_shadow_fault.sh
bash sa_srm_mpc_gazebo/test/run_odom_fault.sh
```
