# Stage 1 性能修复与 Gazebo R1 验证报告

日期：2026-11-14。**结论：R1 部分通过，未完成验收，不具备进入 R2 的条件。** Stage 1 解析梯度候选通过预先固定的数学、数值与离线闭环对照，ROS 零速影子时序达标；首个 Gazebo 低速运动试验触发独立的计划期限报警，已停止所有运动测试。不能证明该报警为误报，也不能证明驱动在计划期限内接收到零速。

当前节点已默认强制影子模式：`shadow_mode:=false` 会被拒绝。原 Stage 1 求解器未修改；本轮开始时的 Stage 1、ROS 适配层和配置快照位于 [baseline/source](../../../results/stage1_r1_optimization_20261114/baseline/source)，[原始文件哈希核对](../../../results/stage1_r1_optimization_20261114/candidate/original_preservation.json)全部一致。独立分支 `codex/stage1-r1-performance` 基于 `ca0f0750fca57234eebe1fc3f7b7f5ad1709b106`，先前未提交文件保留。为避免恢复已发现存在旧指令保持风险的旧监督代码，本轮保留实验性监督修复，但锁定全部运动输出；它不应视为通过运动安全验收。

## A. 原因定位和基线

基线原有测试 167 项通过，ROS 适配测试 24 项通过。R1 历史数据保持原样：原 SLSQP 平均约 317 ms、结果接收平均约 411 ms，313/313 个计划到达时首段过期，机器人仅收到零速。原始报告和数据仍在 `results/r1_20261113/`。

本轮 [cProfile 和调用计数](../../../results/stage1_r1_optimization_20261114/baseline/profile.json)：同一 0.2 m 直线冷启动执行 54 次迭代、2214 次目标调用和 54 次数值梯度，SLSQP 约 340 ms；被嵌套统计的目标调用约 319 ms，其中 rollout 约 275 ms。初始化约 0.8 ms，速度线性约束和输入 Bounds 创建分别约 0.06 ms 和 0.02 ms。统计有 profiler/计时包装开销，各嵌套项不可相加。四场景冷启动均值分别约 320、242、154、288 ms（直线、90°、180°、近目标）。连续 warm 组前三次中的首解必为冷启动；180°案例的种子逻辑触发冷重启，因此三次均未使用 warm seed。原 ROS worker 为避免拒绝计划污染，始终冷启动。

Stage 1 优化变量为 40 个 `[a,ω]` 分量、原始精确速度线性约束；Stage 4 使用同一底层模型敏感度，同时根据障碍物数量增加风险和 Slack 变量/约束。前者原本由 SLSQP 数值差分，后者已有解析目标及几何 Jacobian，二者场景不同，不能直接把耗时作为公平对照。新候选只借鉴模型敏感度递推，不引入 Stage 4 风险、障碍物或 Slack。原速度 `LinearConstraint` 本已提供精确常数 Jacobian，无需数值近似或改变约束。

## B. 数学、数值与性能

候选 [mpc/analytic_solver.py](../../../mpc/analytic_solver.py) 保留原模型、成本、Bounds、速度约束、SLSQP 停止参数、种子、warm-start、可行性校验、投影修复和失败制动；在独立单点缓存中计算原目标和解析梯度。原始实现继续可用。ROS worker 只冷启动候选，不把未执行或被拒绝的计划作为 warm start。验收标准在实现前保存在 [ACCEPTANCE_CRITERIA.md](ACCEPTANCE_CRITERIA.md)，未事后放宽。

- 24 组随机及控制边界附近中心差分样本：目标梯度最大绝对误差 **1.392e-7**，速度约束 Jacobian 最大绝对误差 **5.839e-11**，均在预定 `atol=1e-6, rtol=1e-5` 内。见 [derivative_report.json](../../../results/stage1_r1_optimization_20261114/candidate/derivative_report.json)。
- 36 组同输入冷启动/相同种子 warm 对照均成功，最大目标差 **4.99e-9**；首步加速度/角速度最大差分别 **1.84e-8 m/s² / 1.67e-5 rad/s**，预测序列满足预定容差和原有约束。见 [fixed_comparison.json](../../../results/stage1_r1_optimization_20261114/candidate/fixed_comparison.json)。
- 在相同输入交错测量中，原/候选平均为 **139.68 / 11.43 ms**，P95 为 **305.04 / 21.56 ms**，候选 P99 为 **23.30 ms**。该样本混合冷/暖，不能直接当成整条 ROS 链的延迟。
- 四组独立离线闭环（直线、90°、180°、近目标带速度）原/候选均到达、0 次失败；最大位置差 **4.14e-7 m**、最大航向差 **1.34e-5 rad**、最大速度差 **1.42e-7 m/s**。见 [closed_comparison.json](../../../results/stage1_r1_optimization_20261114/candidate/closed_comparison.json)及各场景 NPZ。它们是离散模型验证，不是 Gazebo 运动验收。

## C. ROS 时序、安全与故障验证

保持原始状态时间戳、100 ms 首段期限、100 ms 墙钟预算、序号/epoch/状态一致性检查。20 Hz 发布器不等待 worker；结果邮箱由同一节点内 100 Hz 稳态 timer 非阻塞检查。为尽可能避免驱动保持过期 Twist，同一 timer 在到期前 15 ms 触发零速，计划切换或结果拒绝时也立即零速；这些是更保守的指令约束，不改变首段有效期或重标时间戳。

[最终零速影子试验](../../../results/stage1_r1_optimization_20261114/shadow/summary.json)预热后 123/123 结果采纳，无过期结果被采纳，出现足够多的正向候选，实际发布全为零；唯一命令发布者为 `/safe_mpc_controller`，仿真组退出后无残留。拆分后的平均 / P95 / P99（ms）：

| 环节 | 平均 | P95 | P99 |
|---|---:|---:|---:|
| 原始里程计接收至请求提交，steady | 17.32 | 32.22 | 36.00 |
| 提交至 worker 开始 | 1.00 | 1.27 | 1.40 |
| worker 内部求解 | 23.59 | 25.19 | 31.65 |
| worker 结束至父邮箱 | 0.22 | 0.42 | 0.67 |
| 父邮箱至 ROS 结果读取 | 4.34 | 9.70 | 9.77 |
| 请求提交至结果接收 | 34.57 | 40.03 | 40.04 |
| 采纳至对应首个发布 tick | 15.72 | 20.28 | 20.34 |

ROS 时钟与 steady 分开统计：里程计接收时 ROS 时钟可因 `/clock` 广播和 DDS 顺序稍落后于消息源时间，不能将该负值当成物理负延迟；未来时间戳在有界缓冲中等时钟追上才处理。15 ms 的早停余量是固定的 ROS 时间初始选择，软件调度和跨话题传递无法因此获得硬实时保证；最终影子样本的稳态 watchdog 周期最大约 11.05 ms，但这不等于运行中端到端接收期限保证。对照 [旧结果轮询](../../../results/stage1_r1_optimization_20261114/shadow_before_poll/summary.json)：预热后 121/125 结果采纳，却没有大于 0.001 m/s 的正向速度候选；新调度产生足够多候选，未延长期限。

自动化故障测试涵盖 worker 卡死/崩溃/超时、失败、迟到和乱序、里程计失效、NaN/Inf、时钟暂停/回跳、目标版本、竞争发布者、已有非零命令后的提前零速、进程组终止且不误伤无关进程。节点级零速测试以假的 publisher 和时间驱动，不是运动中的物理故障注入；真实运动中的求解失败、worker 超时、里程计失联与实际刹停尚未完成。

## D. Gazebo 试验与停止原因

预先固定的低速 0.2 m 直线试验在专用本机域 `ROS_DOMAIN_ID=214`、`ROS_LOCALHOST_ONLY=1` 启动；只加载 Jackal 空场景，未启动旧导航链或连接真机，见 [guard.json](../../../results/stage1_r1_optimization_20261114/d2_short/guard.json)、[launch.log](../../../results/stage1_r1_optimization_20261114/d2_short/launch.log)。运行期间唯一控制发布者为新安全控制器。

独立监视器报告 **`nonzero command persisted past plan expiry`** 后立即结束仿真进程组，无残留；试验未到达，报警时目标距离约 **0.1949 m**、最大位移约 **0.00511 m**、最大平面速度约 **0.00858 m/s**。未继续直线长距离、90°、180°、近目标或故障运动场景。

证据：计划 48 来源状态时间戳 9.827 s，首段在 9.927 s 到期；控制节点以本节点接收的 ROS 时钟计，在 9.920 s 发布 watchdog 零速（steady 1456.758385689）。监视器在试验终止前最后记录的命令是非零（steady 1456.718957315）；它在时钟越过自己关联的期限时仍将该非零指令视为当前指令。节点时钟、独立 `/clock` 订阅与 Twist 跨话题没有全局接收顺序；报警瞬间独立监视器没有保存精确 `/clock` 和命令接收事件，驱动也没有零速接收确认。**因此可能存在观测顺序或接收延迟，也可能存在真实超期；当前证据不足以裁定。** 不能把节点侧先调用 publish 当作驱动按时接收或机器人已经停下。

运动中共接收 46 个求解结果、44 个采纳、2 个收到时已过期；求解平均/P95 为 **24.00/25.32 ms**，提交到接收平均/P95 为 **42.86/47.69 ms**，含一次启动最大约 190 ms。一次首段对照取源状态+0.1 s 附近（最近真值里程计时间差不超过 0.02 s）的 43 个样本，位置误差平均/P95 约 **0.157/0.425 mm**，航向绝对误差平均/P95 约 **0.00116/0.00130 rad**，前向速度绝对误差平均/P95 约 **0.0272/0.0309 m/s**。预测假定完整 0.1 s 首段，而实际只执行有效剩余段且提前零速，里程计速度还由 p3d 世界速度投影，不能把该差异全归因于模型。见 [轨迹、速度与时延图](../../../results/stage1_r1_optimization_20261114/d2_short/diagnostics.png)、[分析](../../../results/stage1_r1_optimization_20261114/d2_short/analysis.json)、[原始 trace](../../../results/stage1_r1_optimization_20261114/d2_short/trace.jsonl)、[里程计](../../../results/stage1_r1_optimization_20261114/d2_short/odom.csv)、[指令](../../../results/stage1_r1_optimization_20261114/d2_short/cmd.csv)。

## E. 回归、文件与恢复建议

最终原有测试 **167 项通过**（2 条 SciPy 边界裁剪警告）；ROS/优化/安全测试 **51 项通过**，Humble 包构建成功。基线、前后影子、短试验和比较结果均单独保存，历史结果未覆盖。主要改动为新增 `mpc/analytic_solver.py`；`sa_srm_mpc_ros/sa_srm_mpc_ros/{core,node,worker,trace,experiment_process}.py` 的调度、安全和观测；及 `sa_srm_mpc_ros/test/` 新增测试。原 Stage 1–5 数学模型和配置未修改。

进入 R1 的主要阻碍是**独立安全监视器观察到的指令期限违规尚无法归因或排除**，而非求解耗时。下一次任务应先在不产生机器人运动的条件下，记录 `/clock`、每个 Twist 的发布/接收、计划 ID 和原始截止时间，并在驱动或受控仿真边界增加可核验的接收/执行确认；明确跨话题重排及仿真时钟滞后的处理，验证期满前零速已到达执行边界、故障和进程组停止可靠。只有重新通过独立故障注入后，才可重新考虑解除影子锁和启动新的短距离运动；不能靠放宽监视器、延长计划寿命或忽略报警继续测试。
