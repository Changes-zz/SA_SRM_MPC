# Stage 3：独立 Spectral Risk

本轮只实现任务书第四节和第七节 Stage 3。MPC、KF、原配置和原测试均保持不变。
Stage 3 接受预测分布和给定机器人候选位置/速度，独立评价风险；没有执行轨迹优化或避障控制。

## 运行

使用现有 requirements.txt，无新增依赖：

```bash
cd /home/changes/科研/SA_SRM_MPC
python3 risk_main.py
python3 risk_main.py --output results/my_stage3_run
python3 tools/verify_stage3_results.py results/my_stage3_run
python3 -m pytest -q
```

默认输出为上海时区时间戳目录。`--config` 可选用其他 Stage 3 YAML 配置；非空输出目录不会被覆盖。
最终验收数据位于 results/stage3_validated，包含完整测试记录及 prior_stage_preservation.json 原文件哈希清单。

## 模块和接口

| 文件 | 内容 |
|---|---|
| risk/random_loss.py | NumPy 向量化 Random Loss，以及用于诊断的距离、表面间距、Closing Speed、Proximity 分量 |
| risk/adaptive_theta.py | 最大位置协方差特征值的平方根；仅由 σ 决定 θ |
| risk/spectral_risk.py | 连续谱函数、精确区间积分谱权重、排序损失加权求和 |
| risk/monte_carlo.py | 完整四维联合采样、只读固定上下文、无随机操作的候选评价 |
| risk/experiment.py | 独立 A/B/C/D、谱权重、联合采样与固定样本实验及记录 |
| risk/_validation.py | 非有限输入、维度和协方差合法性检查 |
| risk_config.yaml | 集中管理 Stage 3 初值、试验参数、随机种子和验收阈值 |
| risk_main.py | 独立运行入口 |
| visualization/risk_plots.py | Loss、θ、谱函数、权重、SRM 和采样图表 |
| tools/verify_stage3_results.py | 不导入 risk 实现，从保存文件独立重算公式与积分 |

基础函数与任务书的输入/输出维度一致：

```python
random_loss(robot_position, robot_velocity, obstacle_positions, obstacle_velocities,
            robot_radius, obstacle_radius, d_safe, h, kappa, v_ref)
# (2,), (2,), (M,2), (M,2) -> (M,)

compute_prediction_uncertainty(position_covariances)  # (N,2,2) -> (N,)
adaptive_theta(sigma, theta_min=0., theta_max=5., sigma_ref=.5)
spectral_function(theta, quantiles)
spectral_weights(theta, sample_count)  # -> (M,)
spectral_risk(losses, weights)  # (M,), (M,) -> float
```

不确定性函数也支持 `(No,N,2,2)` 批次。低层输入协方差要求有限、对称、半正定；浮点级微小非对称会平均，显著非法输入直接拒绝。

## 公式与数值实现

任务书的数学表达全部保留：

```text
d = ||p_R-p_O|| - r_R - r_O
L_p = 1 / (1 + exp((d-d_s)/h))
n = (p_R-p_O) / ||p_R-p_O||
c = max(0, -nᵀ(v_R-v_O))
L = L_p * [1 + κ c²/(c²+v_ref²)]
σ = sqrt(lambda_max(Σ_position))
θ = θ_min + (θ_max-θ_min) * min(σ/σ_ref, 1)
φ_θ(u) = θ exp(θu)/(exp(θ)-1); φ_0(u)=1
w_m = [exp(θm/M)-exp(θ(m-1)/M)]/(exp(θ)-1); w_m(0)=1/M
ρ_θ(L) = Σ_m w_m L_(m), with losses sorted ascending
```

- Sigmoid 用 scipy.special.expit 实现，避免指数溢出。速度饱和比值等价地计算为 `(c/hypot(c,v_ref))²`，避免直接平方溢出。
- 方向分母取 `max(center_distance, direction_epsilon)`，默认 ε=1e-9 m，属于任务书允许的除零保护。位置完全重合时方向为零，c=0，仍保留高 Proximity Loss；这只是方向未定义处的数值约定。
- 谱权重改写为 `exp(θ(m/M-1))*(-expm1(-θ/M))/(-expm1(-θ))`，数学上等价，既避免小 θ 的消减误差，也避免大 θ 的指数溢出。
- θ 不超过 float64 机器精度时使用连续均匀极限，属于浮点精度处理；不修改风险偏好函数。测试覆盖 θ=0、1e-300、1e-12、5、1000 等情形。
- 微小负特征值在开方/采样数值处理中置零；明显非半正定协方差会被拒绝，不会静默修复。
- 谱权重是损失排序后的评价权重，不是障碍物样本真实发生概率。θ 不接收距离或速度输入，不直接放大全部损失。

## 固定样本与权重

```python
import numpy as np
from risk.monte_carlo import prepare_risk_context, evaluate_candidate

# predictions 是一个或多个障碍物的 Stage 2 格式字典。
context = prepare_risk_context(
    predictions, sample_count=64, rng=np.random.default_rng(20261028),
    theta_min=0., theta_max=5., sigma_ref=.5,
)
result = evaluate_candidate(robot_positions, robot_velocities, context, loss_parameters)
```

预测必须包含 `mean_states(N,4)`、`cov_states(N,4,4)`；任务书规定的三个位置/速度子量若存在，会校验其与完整分布一致。
完整四维状态一次性联合采样，保留位置—速度相关性。不同预测时刻按各自边际分布采样；本轮没有构造跨时间联合随机轨迹。

上下文保存只读数组：

- mean_states `(No,N,4)`、cov_states `(No,N,4,4)`。
- samples `(No,N,M,4)`、sigma/theta `(No,N)`、weights `(No,N,M)`。

同一上下文可以评价多条候选位置/速度序列。`evaluate_candidate` 只重算 Loss 和 SRM，不采样、不修改权重；
返回 losses `(No,N,M)`、risks `(No,N)`、total_risk 为所有障碍物和时刻的和。
因此 total_risk 不受单个 Loss 上界约束，而是最多 `No*N*(1+κ)`；它不是碰撞概率。
新上下文使用同一 RNG 的下一批随机数；固定种子重新创建 RNG 则完整复现。后续 Stage 4 才会将此生命周期接入 MPC。

## 初始试验参数

任务书给定的调试设置：M=64、θ_min=0、θ_max=5、σ_ref=0.5 m。默认 N=20、Δt=0.1 s。

未指定数值集中于 risk_config.yaml：机器人/障碍物半径各 0.3 m、d_s=0.5 m、h=0.2 m、κ=1、v_ref=1 m/s；
这些值用于展示距离与速度影响，均为初始试验设置。本轮没有把 Stage 1 机器人改为圆形避障模型。

Random Loss 范围用 20000 个随机状态检查；联合协方差验证使用 50000 个独立四维样本。
这与候选风险评价使用 M=64 是不同实验，不能将大样本协方差检验解释为实际 MPC 的采样规模。
固定四损失示例为 `[0,0.1,0.3,1]`；离线候选为预设 forward/wait/lateral 位置—速度序列。
障碍物预测使用独立构造的 CV Gaussian 边际，包含正/负位置—速度相关性；不启动在线 KF 或 MPC。

## 验收与结果文件

自动化测试覆盖任务书 A/B/C/D、手算 Loss、σ/θ 示例、谱权重非负/归一化/非递减、谱函数区间积分、
固定损失的 θ 单调性、常数损失、上下界、排序置换、数值极限、联合采样、固定上下文、Stage 2 输出兼容和保存记录。

独立验收程序不导入 risk 模块：使用另一个稳定 Sigmoid 表达及直接指数差重算 Loss/权重，
通过数值积分再次检查谱权重和 SRM，核验样本、协方差、源码哈希与前两阶段文件未改变。

results/stage3_validated 包含：

- risk_data.npz：曲线、随机状态、完整联合采样、σ/θ、固定权重、候选 Loss/SRM 和经验协方差。
- fixture_risk.csv：四损失示例的 θ—SRM 曲线。
- summary.json、acceptance.md：16 项独立实验检查和数值指标。
- config_snapshot.json、provenance.json：配置、种子、运行代码 SHA-256。
- loss_and_adaptation.png、spectral_validation.png、monte_carlo_validation.png：三组科学图表。
- test_output.txt、test_results.xml、independent_verification.json、prior_stage_preservation.json：全量测试及回归保留证据。

本轮到 Stage 3 结束。未添加风险代价到 MPC，也未添加避障约束、Slack 或其他 Stage 4–5 功能。
