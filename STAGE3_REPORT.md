# Stage 3 开发与验收报告

日期：2026-10-28（Asia/Shanghai）。范围：任务书第四节 Module 2，以及第七节 Stage 3。

## 结论

Stage 3 独立风险模块验收通过。**141 项测试全部通过**，其中原 Stage 1–2 为 80 项，Stage 3 新增 61 项；无失败、错误或跳过。
16 项独立实验检查全部通过。原有 36 个实现、配置、依赖和测试文件 SHA-256 保持不变，前两阶段功能继续通过回归测试。
本轮到此停止，未向 MPC 接入风险，未开发 Stage 4–5。

## 已实现功能

| 功能 | 内容 |
|---|---|
| Random Loss | 表面间距、稳定 Sigmoid、径向 Closing Speed、乘法速度放大，NumPy 批量输入 |
| Prediction Uncertainty | 位置协方差最大特征值平方根，支持多个障碍物和预测步 |
| Adaptive θ | 仅依赖 σ，严格使用任务书线性增长和饱和表达 |
| Spectral Function | 指数谱函数，含 θ=0 的均匀极限 |
| Spectral Weights | 精确区间积分权重，expm1 稳定数值计算 |
| Spectral Risk | 损失先升序排序，再与对应分位数权重求和 |
| Joint Sampling | 每个未来时刻从完整四维联合分布采样，保留位置—速度相关性 |
| 固定上下文 | 只读样本、σ、θ、权重；重复候选评价不采样、不修改权重 |
| 独立实验和图表 | A/B/C/D、谱权重/SRM、联合协方差、三个预设候选；保存完整输入和数值数据 |

模块与 MPC 解耦。Stage 2 格式的预测字典可以直接输入采样模块，接口兼容性已有测试，但本轮未运行“KF + 风险 + MPC”在线控制流程。

## 公式遵循与初始试验参数

L_p(d)、c=max(0,-nᵀ(v_R-v_O))、L=L_p[1+κc²/(c²+v_ref²)]、σ、Adaptive θ、谱函数、离散权重及排序 SRM 均按原任务书实现。
没有将距离或速度加入 θ，没有将 σ 直接加到 Loss，也没有将谱权重当作真实状态样本概率。

保留任务书初值 θ_min=0、θ_max=5、σ_ref=0.5 m、Monte Carlo M=64；预测数据演示使用 N=20、Δt=0.1 s。
任务书未指定的试验选择集中于 risk_config.yaml：r_R=r_O=0.3 m，d_s=0.5 m，h=0.2 m，κ=1，v_ref=1 m/s，方向保护 ε=1e-9 m。
这些值只用于初始数值演示，没有修改 Stage 1 机器人配置或目标函数。

数值实现采用等价稳定表达：expit 计算 Sigmoid，hypot 计算速度饱和比值，非正指数和 expm1 计算谱权重。
θ 在 float64 机器精度范围内采用均匀连续极限；重合位置采用正则化方向约定；非法协方差拒绝，开方仅修复浮点级负特征值。

## 逐功能测试记录

| 批次 | 结果 |
|---|---:|
| 开发前原 Stage 1–2 回归 | 80 passed |
| Random Loss + σ/θ + 谱函数/权重/SRM | 52 passed |
| 联合采样、固定上下文、Stage 2 输出兼容 | 7 passed |
| 完整独立实验、数据保存、CLI 与图表 | 2 passed |
| 最终完整回归 | 141 passed |

测试包括手算 Loss=0.75、A/B/C/D、旋转/平移不变性、κ=0、重合位置、远距离 Sigmoid、巨大速度、非法参数；
σ=0.2→θ=2、协方差旋转不变性、θ 饱和；谱权重非负/归一化/非递减、区间数值积分、固定损失 θ 单调性、常数损失、范围与排序置换；
θ=0、1e-300、1e-12、5、1000 数值条件；零/秩亏协方差、完整联合采样、候选重复评价以及下一上下文更新样本。

开发中发现一处测试数据把本想设置的切向运动写成了接近运动；按 Closing Speed 定义修正测试速度方向，未修改规定公式。

## 独立数值结果

| 指标 | 结果 |
|---|---:|
| 固定四损失 [0,0.1,0.3,1]，θ=0 | 0.350000000000 |
| 同一损失，θ=5 | 0.785973717136 |
| 20000 个随机状态的最小 Loss | 8.51702e-29 |
| 20000 个随机状态的最大 Loss | 1.89591230 |
| 理论 Loss 上界 1+κ | 2.0 |
| 谱权重求和最大误差 | 2.22e-16 |
| 50000 个联合样本的最大均值误差 | 0.00049386 |
| 50000 个联合样本的最大协方差误差 | 0.00092456 |
| 相同候选重复评价最大差值 | 0.0 |
| 独立参考 Loss 最大误差 | 6.66e-16 |
| 独立参考 SRM 最大误差 | 2.22e-16 |
| 数值积分参考四损失 SRM 最大误差 | 2.22e-16 |

保存上下文的样本形状为 **(2,20,64,4)**：两个障碍物、20 个时刻、每时刻 64 个联合状态样本。
σ 范围 [0.216564, 0.721110] m；对应 θ 范围 [2.165641, 5.000000]，达到上限时按原式饱和。
独立参考程序不导入 risk 模块，以另一种稳定 Sigmoid 表达重算损失、直接指数差重算权重，再对连续谱函数逐区间积分验证 SRM。

## 独立实验验收项

| 项目 | 通过 |
|---|---|
| A_distance_loss_decreases | True |
| B_closing_loss_increases | True |
| C_receding_equals_proximity | True |
| D_random_losses_bounded | True |
| theta_zero_equals_empirical_mean | True |
| fixed_loss_risk_nondecreasing | True |
| weights_nonnegative | True |
| weights_normalized | True |
| weights_nondecreasing | True |
| constant_loss_invariant | True |
| risk_within_sample_bounds | True |
| joint_mean_recovered | True |
| joint_covariance_recovered | True |
| same_candidate_exact_repeat | True |
| evaluation_does_not_draw_randomness | True |
| candidate_risks_differ | True |

## 图表与候选风险检查

已检查三组图表：

1. loss_and_adaptation.png：距离增大时 Loss 减小；固定距离下 Closing Speed 越大 Loss 越大；远离运动等于 Proximity；θ 只由不确定性变化并在 σ_ref 处饱和。
2. spectral_validation.png：θ=0 的谱函数和权重均匀；θ 增大时提高高分位数权重；固定四损失 SRM 随 θ 非递减。
3. monte_carlo_validation.png：候选与障碍物采样、逐时刻风险、联合样本散点和经验协方差。经验协方差保留 x-vx 约 +0.03、y-vy 约 -0.03 的相关项。

三个预设候选的累计风险（逐障碍物、逐预测步求和）：

| 给定候选 | 累计 SRM |
|---|---:|
| forward | 29.29445248 |
| wait | 15.44787268 |
| lateral | 10.38648410 |

这些结果验证风险评价能区分候选，不能解释为已经完成绕行、等待决策或避障优化。
累计风险的上界为 No*N*(1+κ)，不是单个 Loss 上界，也不是碰撞概率。

## 发现的问题与限制

- M=64 是初始调试规模，逐时刻风险可因预测分布变化和有限采样产生局部波动。未为改善曲线外观添加平滑项或改写风险公式；只在固定损失分布下检验 θ 单调性。
- 相同上下文重复评价严格相同；下一上下文重新采样后风险可变化。固定种子复现不代表 Monte Carlo 误差为零。
- 50000 样本用于独立联合协方差核验，未替换候选风险评价的 M=64。
- 完整四维联合分布保留同一时刻的位置—速度相关性；未来不同时刻按边际分布分别采样，不声称构造了跨时间联合随机轨迹。
- 重合位置没有唯一的径向方向，ε 正则化给出有限值；该数值约定不代表重合状态无风险。
- Stage 3 风险值没有接入 MPC，尚未验证闭环动态避障、控制振荡或实时求解性能。这些属于后续 Stage 4。

## 交付与复现

```bash
cd /home/changes/科研/SA_SRM_MPC
python3 risk_main.py --output results/my_stage3_run
python3 tools/verify_stage3_results.py results/my_stage3_run
python3 -m pytest -q
```

- STAGE3_README.md：公式、接口、参数选择、固定样本生命周期和输出说明。
- risk_config.yaml：本阶段集中配置。
- results/stage3_validated/risk_data.npz、fixture_risk.csv：原始输入、采样、权重和风险数据。
- summary.json、acceptance.md、independent_verification.json：数值验收结果。
- 三张 PNG：Loss/Adaptive θ、Spectral Risk、Monte Carlo 评价图。
- test_output.txt、test_results.xml：完整测试记录。
- prior_stage_preservation.json、provenance.json：旧文件未变和本轮源码哈希记录。

Stage 3 已完成并停止，等待用户确认后再进入 Stage 4。
