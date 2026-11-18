# SA-SRM-MPC 最终验收与核心机制验证报告

日期：2026-11-02（Asia/Shanghai）。依据：[算法实现任务书](/home/changes/科研/SA_SRM_MPC/docs/01_任务书与总体设计/SA_SRM_MPC_算法实现任务书.md) 第七节 Stage 1–5、第九节 Level 1–3，以及本轮两组对照要求。

## 1. 验收结论与适用范围

**三个必需核心模块、完整闭环和初步稳定性达到任务书 Level 1–3 的基础验收标准。自适应 θ 的性能优势尚未得到本轮实验支持。**

- 原 158 项测试本轮重新运行通过；新增 9 项验收工具/机制隔离测试通过；合并 **167 passed，0 失败、0 错误、0 跳过**。保留 2 条 SLSQP 搜索点越界裁剪提示，最终计划与执行输入另行检查通过。
- 原 Stage 1 的 8 场景、Stage 2 的 9 噪声组合、Stage 3 独立实验、Stage 4 的 2 场景和 Stage 5 的 5 次运行，均在结果副本上重新通过独立数值核验。没有改写既有结果来更新验收结论。
- 本轮只运行原有 2 个场景×3 种配置，共 **6 次闭环、597 个执行周期**。全部到达目标、无实际碰撞，数值审计全部通过。
- 四组配对的共同时间段内，障碍物真值、位置观测、KF 后验/预测、协方差及 Monte Carlo 样本逐元素完全相同；A 组的 θ 和谱权重也完全相同。
- 开发前全部 **525 个既存非缓存文件 SHA-256 未变**，包括 Stage 1–5 核心代码、原测试、配置、报告和结果。本轮只新增独立验收脚本、测试、文档和结果。

这里的“通过”限于任务书要求的基础数值正确性、开放环境动态避障和初步运行检查。不包含硬实时、全局最优、任意环境零碰撞或相对对照组全面优越的结论。

总状态见 [final_gate.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/final_gate.json)，测试见 [final_tests.txt](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/final_tests.txt)。

## 2. 任务书完成度核查表

状态分为“已数值验证”“仅实现/局部验证”“不足/未开展”。必需核心公式中，没有发现仅写出代码、完全没有数值证据的项目。

| 对应要求 | 实际实现与验证证据 | 状态及边界 |
|---|---|---|
| Stage 1：四维 Unicycle、二维控制 | [robot_dynamics.py](/home/changes/科研/SA_SRM_MPC/mpc/robot_dynamics.py)；手算步进、旧速度/航向更新位置、整段 rollout 和本轮逐执行步/全部预测步重算 | 已数值验证 |
| Stage 1：Goal/Control Cost、无 Terminal Cost | [mpc_objective.py](/home/changes/科研/SA_SRM_MPC/mpc/mpc_objective.py)；τ=1…N、R/D 对角权重及首个 Δu 相对上一实际输入的测试；本轮逐周期重算 | 已数值验证；没有附加终端或速度代价 |
| Stage 1：SLSQP、滚动执行、速度/输入限制 | [constraints.py](/home/changes/科研/SA_SRM_MPC/mpc/constraints.py)、[mpc_solver.py](/home/changes/科研/SA_SRM_MPC/mpc/mpc_solver.py)；线性累积加速度速度约束、输入边界，实际仅执行第一步 | 已数值验证 |
| Stage 1：不同初始朝向及目标到达 | [test_simulation.py](/home/changes/科研/SA_SRM_MPC/tests/test_simulation.py)；8 个保存场景重核验；到达同时要求误差≤0.1 m、速度≤0.05 m/s | 已数值验证；有限初值集合 |
| Stage 2：CV 真值与位置观测分离 | [dynamic_obstacle.py](/home/changes/科研/SA_SRM_MPC/environment/dynamic_obstacle.py)；观测仅二维位置，速度通过滤波估计 | 已数值验证；真实过程严格匀速 |
| Stage 2：A/H、Kalman Gain、Joseph 更新 | [kalman_filter.py](/home/changes/科研/SA_SRM_MPC/prediction/kalman_filter.py)；手算、Gaussian conditioning 独立公式和 1000 次小 R 更新检查 | 已数值验证 |
| Stage 2：N 步联合预测及协方差 | [obstacle_predictor.py](/home/changes/科研/SA_SRM_MPC/prediction/obstacle_predictor.py)；完整四维均值/协方差及位置、速度子量；闭式传播、时间对齐、非破坏性测试 | 已数值验证 |
| Stage 2：对称、半正定及噪声影响 | [Stage 2 报告](/home/changes/科研/SA_SRM_MPC/docs/02_阶段说明与报告/STAGE2_REPORT.md)；9 组 Q/R、真值/观测/估计/未来预测、噪声曲线及本轮重核验 | 已数值验证；没有概率覆盖率或非匀速鲁棒性结论 |
| Stage 3：Random Loss | [random_loss.py](/home/changes/科研/SA_SRM_MPC/risk/random_loss.py)；距离、接近速度、远离运动、有界性 A–D、重合与溢出保护测试 | 已数值验证；ε 方向正则化沿用原实现 |
| Stage 3：σ 与 Adaptive θ | [adaptive_theta.py](/home/changes/科研/SA_SRM_MPC/risk/adaptive_theta.py)；σ=√λmax(Σ)、仅由 σ 线性增长并饱和、旋转不变性和规定例子 | 已数值验证；自适应优越性不足 |
| Stage 3：谱函数、权重和排序 SRM | [spectral_risk.py](/home/changes/科研/SA_SRM_MPC/risk/spectral_risk.py)；精确区间积分、θ=0 极限、非负/归一化/非递减、常数损失、范围与四损失样例 | 已数值验证 |
| Stage 3：四维联合采样 | [monte_carlo.py](/home/changes/科研/SA_SRM_MPC/risk/monte_carlo.py)；50,000 样本恢复均值、完整协方差及位置—速度相关项；零/秩亏协方差 | 已数值验证；各预测时刻分别采边际分布，不声称跨时刻联合随机轨迹 |
| Stage 3/5：单次 MPC 内固定样本 | 同一只读 context 供目标、梯度及约束复用；本轮逐次拦截实际求解器评价，检查样本/θ/权重字节和 RNG 状态不变 | 已数值验证；每周期准备一次、周期间更新 |
| Stage 4：完整目标与风险影响控制 | [evaluation.py](/home/changes/科研/SA_SRM_MPC/integration/evaluation.py)；原 SRM 与批量适配对比、中心差分验证导数、逐周期完整目标重算、既有 λ_R=0/20 单次优化测试和本轮 A 对照 | 已数值验证；分段导数测试不构成所有非光滑点的可微性证明 |
| Stage 4：动态几何约束与 Slack | 同一文件使用 χ² 安全裕量、每障碍物/每预测步非负 s、λ_sΣs²；独立重算残差与代价；首步保护测试 | 已数值验证；非零 Slack 不能保留原严格概率解释 |
| Stage 4：闭环及真值隔离 | [simulation.py](/home/changes/科研/SA_SRM_MPC/integration/simulation.py)；观测→KF→预测→固定风险输入→SLSQP→执行；求解器不接收真实未来轨迹 | 已数值验证；真值仅生成观测及离线碰撞评分 |
| Stage 4：避障后到达、振荡、失败频率 | 原 2 场景、本轮 6 次闭环与历史 5 次种子验证；到达、实际区间间距、回退率和符号翻转统计 | 已数值验证；同向场景绕圈、局部角速度突变仍存在 |
| Stage 5：Warm Start | [solver.py](/home/changes/科研/SA_SRM_MPC/integration/solver.py)；控制/Slack 移位并用当前预测修复，本轮捕获 SLSQP 初猜逐元素核验；回退后清缓存 | 已数值验证；未比较 Warm Start 的性能收益 |
| Stage 5：求解失败与安全回退 | 状态失败、非有限解、异常注入；成功解的首步 Slack/均值间距保护；可行最大制动和零角速度；下一次 Δu 使用实际回退输入 | 已数值验证；制动不保证避免物理上已不可避免的碰撞 |
| Stage 5：接口/参数 | [test_stability_stage5.py](/home/changes/科研/SA_SRM_MPC/tests/test_stability_stage5.py)；Δt=0.2、N=12、M=24 传递；多障碍物风险求和及约束/Slack 维度 | 已局部数值验证；多障碍物完整闭环仅有代码路径，尚未验收 |
| Stage 5：初步计算效率 | 本轮重新测量完整组流水线、求解均值/P95/最大值及超 100 ms 周期 | 初步门槛通过；硬实时不足，见第 6 节 |
| §5.8 圆形静态障碍物 | 当前验证环境无静态障碍物，没有实现静态地图约束和静态避障实验 | 未实现；任务书允许初期开放环境，属于可选后续完善 |
| 复杂场景、传感故障与模型失配 | 未开展非匀速、遮挡、漏帧、不规则时间戳、复杂地图/硬件闭环 | 不足/未开展；不计作本次必需核心公式完成证据 |

阶段入口保持原状：[main.py](/home/changes/科研/SA_SRM_MPC/main.py) 是 Stage 1；完整集成入口为新增的 [integrated_main.py](/home/changes/科研/SA_SRM_MPC/integrated_main.py)。本轮对照入口为 [final_validate.py](/home/changes/科研/SA_SRM_MPC/final_validate.py)，没有重构旧入口。

## 3. 核心数值证据

### 3.1 KF 与协方差

任务书规定 A、H 和传播形式，没有指定 Q/R 的数值。现有实现的试验选择为 Q=σ_a²GGᵀ，G=[0.5Δt²I; ΔtI]，R=σ_m²I；不是新增任务书公式。Stage 2 默认 σ_m=0.15 m，集成设置原已使用 0.05 m，本轮各组统一保持集成设置，未因对照结果修改。

Stage 2 既有默认结果重核验：位置测量 RMSE 0.21546 m，KF 估计 RMSE 0.05462 m，速度 RMSE 0.01908 m/s，2 s 未来位置 RMSE 0.08807 m；这些主要指标采用原声明的 3 s 预热，并另存全时段指标。

本轮六次闭环从测量重新计算 KF，协方差使用独立 Gaussian conditioning 公式而非调用原 Joseph 实现；未来协方差使用 A^τP(A^τ)ᵀ+ΣA^iQ(A^i)ᵀ。最大绝对误差如下：

| 项目 | 最大误差 |
|---|---:|
| 实际/预测机器人状态及障碍物真值 | 4.44e-15 |
| KF 状态均值 | 4.44e-16 |
| KF 协方差 | 5.55e-17 |
| 未来状态均值 | 8.88e-15 |
| 未来状态协方差 | 2.66e-15 |
| σ / θ | 0 / 0 |
| 谱权重 | 1.71e-15 |
| 每步 SRM | 7.77e-16 |
| 总目标及分项代价 | 5.68e-14 |

所有保存后验/未来协方差最大不对称量为 0，最小特征值约 1.0244e-4；松弛后几何约束最小残差 -4.44e-16，属于浮点级误差，远小于原 1e-6 容差。见 [numerical_audits.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/numerical_audits.json)。

### 3.2 Loss、谱风险与样本生命周期

本轮重核验原四损失例子 [0,0.1,0.3,1]：ρ₀=0.35，ρ₅=0.785973717136；独立数值积分验证权重。原 20,000 随机状态损失均在 [0,2] 内；原联合采样实验最大协方差误差约 9.25e-4。完整闭环逐周期重新用独立 Loss 公式、直接指数差权重、排序和加权重算风险，没有只检查“程序运行无报错”。

新增 [test_final_validation.py](/home/changes/科研/SA_SRM_MPC/tests/test_final_validation.py) 的 9 项测试覆盖：机制配置隔离；固定 θ 保留样本/RNG/安全裕量；非法固定 θ；实际求解每次评价的只读样本和 RNG 不变；控制变化/失败计数口径；公平性错误检测和工厂恢复；控制及 Slack 的 Warm Start 移位/修复。

## 4. 两组对照的公平性与协议

协议见 [protocol.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/protocol.json)。固定 θ=2.5 在运行前取原 [0,5] 中点，没有看结果后选择 θ。没有权重扫描或种子筛选。

| 配置 | λ_R | θ | 其余模型/代价/约束/回退 |
|---|---:|---|---|
| full | 2 | 原 σ 自适应公式 | 原配置 |
| lambda_zero | 0 | 同 full | 完全相同，包括动态约束及 Slack |
| fixed_theta | 2 | 固定 2.5 | 完全相同 |

机器人初始 [0,0,0,0]、目标 [5,0]。横穿障碍初始 [2.5,-1.8,0,0.6]，同向障碍初始 [1.8,0,0.4,0]；全部使用原测量种子 20261031、采样种子 20261032。Δt=0.1 s、N=20、M=64、λ_s=5000、d_min=0.1 m、δ=0.1 和首步保护均不变。

固定 θ 通过验收工具的局部适配器替换 context 的 θ/权重，完整 Gaussian 采样和 σ 不变；不修改原自适应函数，也不把 θ_min=θ_max 伪装成合法的自适应参数。

公平性核验共同比较周期为横穿 A/B 各 73、同向 A 为 110、B 为 133；所有外生输入误差为 0。各控制器独立到达后终止，没有将不同长度数组补零，见 [fairness.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/fairness.json)。

## 5. 闭环对照结果

最小间距为圆形实体的真实表面间距，含采样帧之间的执行线段最近点；到达同时要求位置和速度条件。控制总变化 TV_a=Σ|Δa|、TV_ω=Σ|Δω|，包含相对初始上一实际输入的第一项，两个不同单位分别报告。全量数据及 Δu 平方和见 [metrics.csv](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/metrics.csv)。

| 场景 | 配置 | 到达 s | 路径 m | 最小间距 m | 碰撞 | TV_a (m/s²) | TV_ω (rad/s) | 求解失败 / 保护拒绝 / 总回退 |
|---|---|---:|---:|---:|---|---:|---:|---|
| 横穿 | full | 7.3 | 5.74450 | 0.168497 | 无 | 3.29615 | 15.25517 | 2 / 0 / 2 |
| 横穿 | λ_R=0 | 7.4 | 5.82576 | 0.151324 | 无 | 3.31251 | 14.99906 | 2 / 0 / 2 |
| 横穿 | 固定 θ | 7.3 | 5.74342 | 0.168519 | 无 | 3.29736 | 15.08398 | 2 / 0 / 2 |
| 同向 | full | 13.3 | 9.88171 | 0.118434 | 无 | 6.05223 | 25.41380 | 2 / 1 / 3 |
| 同向 | λ_R=0 | 11.0 | 7.56323 | 0.115269 | 无 | 11.35218 | 43.06759 | 2 / 1 / 3 |
| 同向 | 固定 θ | 13.4 | 9.90958 | 0.118794 | 无 | 6.04893 | 27.24632 | 2 / 1 / 3 |

“求解失败”严格计 SLSQP 非成功，“保护拒绝”计 SLSQP 成功但被首步保护拒绝；原 summary 的 solver_failures 字段实际是总回退数，保留原记录而另列准确口径。六次共 12 次求解失败、3 次保护拒绝，合计 15 次回退。

### 5.1 A：风险代价确实影响运动，但存在代价权衡

横穿 full 相对 λ_R=0 的最小间距增加约 0.01717 m，路径短约 0.08126 m，到达早 0.1 s；角速度 TV 略高约 1.7%，没有得到所有平滑性指标都更好的结论。

同向 full 相对 λ_R=0，最小间距仅增加约 0.00317 m；加速度 TV 减少约 46.7%，角速度 TV 减少约 41.0%，但到达晚 **2.3 s**，路径长 **2.31848 m**。共同时间段内最大同时刻位置差约 0.665 m，说明风险项已改变闭环运动，不能解释为无效项。

可视化发现两组同向轨迹都发生目标附近回转/绕圈，full 圈更大。这是本轮保留的问题，没有为得到预期结果调参或改变公式。当前证据支持风险项改变控制取舍，不支持其全面提高导航效率。

![A：同向场景轨迹对比](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/A_moving_ahead_trajectory.png)

### 5.2 B：自适应与固定 θ 的闭环差异较小

横穿两组到达时间相同，共同时间段最大同时刻位置差 **0.001757 m（约 1.8 mm）**；同向到达时间差 0.1 s，最大同时刻位置差 **0.019639 m（约 2 cm）**。两场景中固定 θ 的最小间距还略大，差值分别约 0.022 mm 和 0.360 mm；不能据此声称有实用安全收益或统计显著差异。

θ 本身确实不同：完整组整个运行的 θ 范围约 [0.195,5]，固定组恒为 2.5。但在真实间距≤原 d_safe=0.5 m 的交互周期，预测 σ 约 0.0195–0.0623 m，自适应 θ 约 0.195–0.622；滤波已将不确定性明显收缩。

为解释差异小的问题，对**完全相同的 full 计划和相同样本**仅替换谱权重离线重评分：交互期间固定 θ 的累计预测 SRM 相对自适应平均增加约 **2.59%（横穿）/3.28%（同向）**，平均每个预测损失集合的样本标准差分别约 0.0228/0.0348。说明即使 θ 数值差异明显，当前损失分布下风险分数变化仍较小。见 [mechanism_diagnostics.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/mechanism_diagnostics.json)。

保持不变的动态安全约束也能使 λ_R=0 避障，不能把所有安全行为归功于 SRM。松弛后几何约束的平均活跃比例，横穿 full/λ_R=0 约为 10.6%/14.1%，同向约为 8.7%/39.8%，与约束参与决策的解释一致，但不构成“约束是唯一主因”的证明。

原 λ_R=2 决定这种风险分数差异在目标中的绝对影响；本轮未扫描权重，不能认定权重过小是主因。交互期间 full 的加权风险约占目标总和的 20.2%/38.0%，也不能简单说风险项始终可以忽略。非线性非凸求解、相似局部解和 Warm Start 都可能影响输出，未做因果拆分。

**因此，自适应 θ 的计算及接入正确已验证；它相对固定 θ 的导航优势仍未证实。** 当前场景匀速、低噪声且较快收敛，不提供持续高不确定性的对照证据。本轮按要求未增加场景、噪声级别或其他对照。

![B：横穿场景轨迹对比](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/B_crossing_trajectory.png)

### 5.3 图表与逐周期数据

八张图均已人工查看。轨迹图标出机器人/障碍物相同时间的位置，避免把空间轨迹相交误解为同一时刻碰撞。曲线包括目标距离、区间最小间距、速度、加速度、角速度、求解时间、θ 范围、公共风险评分和 Slack。

| 对照/场景 | 轨迹 | 九项曲线 |
|---|---|---|
| A 横穿 | [轨迹](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/A_crossing_trajectory.png) | [曲线](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/A_crossing_curves.png) |
| A 同向 | [轨迹](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/A_moving_ahead_trajectory.png) | [曲线](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/A_moving_ahead_curves.png) |
| B 横穿 | [轨迹](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/B_crossing_trajectory.png) | [曲线](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/B_crossing_curves.png) |
| B 同向 | [轨迹](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/B_moving_ahead_trajectory.png) | [曲线](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/B_moving_ahead_curves.png) |

公共风险评分使用完整组的相同时刻自适应权重，离线重算两组已保存计划；不直接混比两个不同 θ 风险定义的数值。该评分不是碰撞概率，也不是在同一机器人状态下重求解的反事实最优值。

## 6. 约束、回退与实时性能

完整组两场景各在周期 0、1 发生 SLSQP 状态 8（Positive directional derivative for linesearch）并制动；同向周期 40 另发生一次 SLSQP 成功但首步 Slack 超阈值的保护回退。实际输入和速度始终满足限制，失败缓存清除，后续控制变化相对真实回退输入计算。

完整组最大未来 Slack 横穿约 1.834 m、同向约 3.110 m，主要出现在初始化不确定性较大时，包括回退计划。已接受计划的最大首步 Slack 分别约 0.00314 m、0.01344 m，低于原 0.02 m 拒绝阈值；不能用“松弛后约束满足”替代严格的无松弛安全保证。

| 场景/配置 | 求解均值 ms | 求解 P95 ms | 求解最大 ms | 完整流水线均值 ms | 超 100 ms 周期 |
|---|---:|---:|---:|---:|---:|
| 横穿 full | 36.85 | 96.80 | 141.14 | 37.36 | 4/73 |
| 横穿 λ_R=0 | 32.37 | 81.25 | 115.99 | 32.79 | 1/74 |
| 横穿 固定 θ | 35.33 | 96.57 | 113.14 | 35.76 | 3/73 |
| 同向 full | 36.29 | 81.75 | 115.66 | 36.72 | 1/133 |
| 同向 λ_R=0 | 60.70 | 126.10 | 155.34 | 61.16 | 24/110 |
| 同向 固定 θ | 37.97 | 93.69 | 113.75 | 38.44 | 3/134 |

所有配置均满足沿用的初步条件：求解均值≤100 ms、完整流水线均值≤100 ms、求解 P95≤250 ms。完整组仍有 5/206 个周期超过 100 ms，全部六次共 36/597，因此**不满足“所有周期均在 100 ms 内”的硬实时条件**。文件输出和图表不计入流水线时间；当前按离散步推进仿真，不模拟迟到控制对真实执行的影响。

这是单机顺序运行的描述性耗时，没有重复计时、随机执行顺序或硬件部署证据。λ_R=0 组仍计算风险供记录，固定 θ 组有生成原上下文后替换权重的额外适配开销；不把这些结果解释成删除模块后的速度收益或统计性能结论。

## 7. 第九节 Level 1–3 判定

| 级别 | 本轮判定 | 直接依据 | 不能推出的结论 |
|---|---|---|---|
| Level 1：基础功能 | **通过** | 三核心模块的独立测试、手算/闭式/独立数值积分、本轮全量回归与保存数据审计 | 任意噪声/模型失配下的估计精度或置信覆盖率 |
| Level 2：完整算法 | **通过（当前开放环境和单动态障碍物）** | KF→SRM→约束 MPC 完整闭环，原/新场景全部到达，风险影响优化，未使用真实未来轨迹 | 多障碍物复杂环境、全局最优或路径效率理想 |
| Level 3：程序稳定性 | **通过任务书的初步运行检查** | 接口、参数、固定样本、约束、Warm Start、求解失败/非有限解/保护回退及初步耗时均有验证 | 数学稳定性、所有异常自动恢复、严格概率安全或硬实时保证 |

未通过/证据不足的扩展主张：自适应 θ 优于固定 θ、完整算法全面优于 λ_R=0、无绕圈、任意环境零碰撞、每周期≤100 ms、多障碍物完整闭环鲁棒性。这些不冒充已经通过的基础验收项。

非法位置观测会被检测并抛出错误，现有模拟器不提供统一的漏帧/坏数据恢复流程；SLSQP 回退测试不能等同于所有传感器或软件故障的恢复验证。图像中的局部角速度突变/饱和与绕圈仍需后续另行研究，本轮没有为消除它们修改任务书公式。

## 8. 交付、复现与停止

- [运行与指标说明](/home/changes/科研/SA_SRM_MPC/docs/05_模块使用说明/final_validation/README.md)：协议、固定 θ 适配、完整复现命令、时间与控制变化口径。
- [metrics.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/metrics.json)、[metrics.csv](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/metrics.csv)：六次完整结果。
- [comparisons](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/comparisons)：各场景/配置的全部真值、观测、KF 均值/协方差、样本、θ、权重、计划、输入、Slack、风险、日志及配置快照。
- [archive_audit/summary.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/archive_audit/summary.json)：既有 Stage 1–5 结果的本轮重核验。
- [preservation_manifest.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/preservation_manifest.json)、[validation_provenance.json](/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/validation_provenance.json)：旧文件保护和新工具版本记录。

本轮没有开展大规模消融、其他规划算法、Gazebo 或核心模块重构。最新额度查询剩余约 90%（5 小时窗口）/91%（周窗口），未触发不足 7% 的停止条件。
本轮验收、两组最小机制验证和报告完成后停止，等待用户确认下一步。
