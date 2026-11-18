# Stage 2：Kalman Filter Prediction

本轮实现任务书第三节 Module 1 和第七节 Stage 2，不接入 MPC 避障。
Stage 1 的入口、配置、控制器和原有测试保留；Stage 2 使用独立入口和配置。

## 运行

使用已有 requirements.txt，无新增依赖。项目根目录运行：

```bash
cd /home/changes/科研/SA_SRM_MPC
python3 prediction_main.py
python3 prediction_main.py --suite --output results/my_stage2_run
python3 tools/verify_stage2_results.py results/my_stage2_run
python3 -m pytest -q
```

默认单场景也生成全部数值数据和两张图；`--suite` 运行三种测量噪声与三种滤波过程噪声的九种组合。
输出默认存入上海时区时间戳目录；明确指定非空输出目录时拒绝覆盖。
`--config /path/to/prediction_config.yaml` 可选择新试验配置。
Stage 1 仍通过 `python3 main.py` 运行，Stage 2 不向其传入障碍物或修改目标函数。

## 代码组织

| 文件 | 职责 |
|---|---|
| prediction_config.yaml | 集中管理 Stage 2 模型、先验、噪声、随机种子、验收阈值和显示参数 |
| prediction/kalman_filter.py | A、H、试验 Q 构造、输入校验、标准 KF 与 Joseph 更新 |
| prediction/obstacle_predictor.py | 等间隔位置观测更新、非破坏性 N 步预测及规定的五类输出 |
| prediction/settings.py | Stage 2 配置校验和预测器创建 |
| environment/dynamic_obstacle.py | 严格匀速真实状态与二维带噪位置传感器 |
| prediction/experiment.py | 独立实验、离线真值评分、数值核验和数据保存 |
| visualization/prediction_plots.py | 轨迹、误差、速度、预测协方差与噪声对比图 |
| prediction_main.py | 独立命令行入口，不调用 MPC |
| tests/test_prediction_filter.py | 矩阵、手算更新、Joseph 长序列和非法输入测试 |
| tests/test_obstacle_predictor.py | 预测接口、索引、闭式传播、交叉协方差和不确定性边界情况 |
| tests/test_prediction_experiment.py | 估计性能、九组噪声、复现和完整保存数据测试 |
| tests/test_prediction_visualization.py | 入口、图表导出及拒绝覆盖测试 |
| tools/verify_stage2_results.py | 从磁盘独立核验结果，可比较 Stage 1 基线 |

## 滤波和预测接口

```python
import numpy as np
from prediction.obstacle_predictor import ObstaclePredictor
from prediction.kalman_filter import acceleration_process_covariance

predictor = ObstaclePredictor(
    initial_mean=[0, 0, 0, 0],
    initial_covariance=np.diag([4., 4., 1., 1.]),
    process_covariance=acceleration_process_covariance(.1, .05),
    measurement_covariance=np.eye(2) * .15**2,
    dt=.1,
    horizon=20,
)
mean, covariance = predictor.update(np.array([1.0, 2.0]))  # position only
prediction = predictor.predict_horizon(20)
```

输出规定如下，全部使用状态顺序 `[x,y,vx,vy]`：

| 键 | 维度 | 含义 |
|---|---|---|
| mean_states | (N,4) | 完整四维状态均值 |
| cov_states | (N,4,4) | 四维联合状态协方差，保留位置—速度相关性 |
| mean_positions | (N,2) | 位置均值 |
| mean_velocities | (N,2) | 速度均值 |
| cov_positions | (N,2,2) | 位置协方差子块 |

未来第 0 行对应 τ=1、t+Δt，而不是当前状态。
`predict_horizon()` 可省略参数以使用配置的 N。预测不会修改当前后验、观测次数或下一次更新的时间。
返回数组为独立数据，不与预测器内部状态共享可写内存；完整四维联合预测供后续阶段使用，本轮不采样、不计算风险。

## 时间与观测约定

- 初始先验位于 t=0，来自配置，与真实障碍物初始状态独立。初始速度均值为零，使用较大速度先验方差。
- 首次 `ObstaclePredictor.update()` 仅用 t=0 的二维位置观测修正先验，不多推进一个 Δt。
- 后续每次更新代表下一帧等间隔观测，先执行 `A mean`、`A P Aᵀ+Q`，再观测修正。
- 低层 `KalmanFilter.predict()` 与 `update()` 分别只负责预测和修正；与高层自动推进接口不要重复调用。
- 传感器仅输出 `[measured_x, measured_y]`；四维“观测”会被拒绝。真值仅用于生成观测及事后评分，预测器不读取真实速度或未来轨迹。
- 当前接口假设固定 Δt、每帧都有观测；丢帧和不规则时间戳未纳入本轮范围。

## 数学和初始试验选择

A、H、状态预测和协方差传播完全按任务书 §3。Kalman Gain 通过线性方程求解，不显式求逆。
后验协方差采用 `(I-KH) P (I-KH)ᵀ + K R Kᵀ`，并仅消除浮点计算的微小非对称性；不通过特征值截断掩盖非法协方差。
输入协方差要求有限、对称、半正定；R 要求正定，以保证测量更新的可解性。

任务书未指定数值 Q、R，初版选用每个采样区间独立、区间内恒定的随机加速度模型：

```text
G = [0.5 Δt² I₂; Δt I₂]
Q = σ_a² G Gᵀ
R = σ_m² I₂
```

这里 σ_a 的单位为 m/s²，是每步加速度标准差，不是连续时间白噪声谱密度，不能与另一种含 Δt³/3 的离散化公式混用。
这是对未指定噪声的初始建模选择，未改动任务书的 KF 传播公式；低层接口也接受其他合法完整 Q、R 矩阵。

默认 Δt=0.1 s、N=20；σ_a=0.05 m/s²、σ_m=0.15 m；初始先验均值全零、P₀=diag(4,4,1,1)。
真实状态初始为 `[-1,1,0.6,-0.2]`，真实运动严格匀速，真实过程噪声为零。
因此 Q=0 是匹配场景，正 Q 是滤波器模型容差/噪声敏感性试验；不能将较大 Q 解释为更准确。
测量噪声与 R 匹配；九组组合共用固定随机种子，对相同 R 的不同 Q 使用完全相同的观测。

共记录 t=0…20 s 的 201 个观测。主要误差指标在预热 3 s 后计算，反映从零速度先验估计速度的收敛过程。
同时保存全时段位置/速度 RMSE，避免隐藏初始化误差。RMSE 均为二维误差向量范数的均方根。
二维位置不确定性区域使用 `χ²(df=2,0.95)` 缩放协方差，速度阴影为一维边际 95% 高斯区间；二者缩放含义不同。

## 输出和验收

每场景保存：

- prediction_data.npz：times、truth、measurements、estimates、covariances、gains、innovations、innovation_covariances，以及规定的五类预测数组。预测数组前面增加观测时间维度 T，例如 cov_states 为 (T,N,4,4)。
- matrices.npz：实际 A、H、Q、R 和初始协方差。
- observations.csv：时间和二维位置观测；state_estimation.csv：真值、估计和误差，供离线分析。
- summary.json、config_snapshot.json、provenance.json：指标/验收状态、完整配置、随机种子与源码 SHA-256。
- prediction_overview.png：真实/观测/估计/预测轨迹、误差、真实与估计速度、不确定性变化。
- forecast_uncertainty.png：t=10 s 的预测局部视图和多个预测时刻的 95% 位置椭圆。

套件额外保存 comparison.csv、suite_summary.json、acceptance.md、noise_comparison.png。
最终验证目录 results/stage2_validated 还包含测试文本、JUnit XML、Stage 1 原文件哈希清单、Stage 1 重跑数据和 independent_verification.json。

初始验收规则为：均值/协方差传播与闭式解误差≤1e-10、协方差对称且特征值≥-1e-10；
固定试验中滤波位置 RMSE 小于测量 RMSE、速度 RMSE≤0.25 m/s。
这些性能阈值属于初始数值实验，不是普适收敛保证。
默认试验的未来位置方差随时间增长；一般情况下负的位置—速度相关性可能使其短时下降，对此另有反例测试。

Stage 1 完整数值回归复现：

```bash
python3 main.py --suite --output results/my_stage2_run/stage1_regression
python3 tools/verify_stage2_results.py results/my_stage2_run \
  --stage1-baseline results/stage1_validated \
  --stage1-run results/my_stage2_run/stage1_regression
```

Stage 2 到此结束。没有实现 Spectral Risk、MPC 避障或 Stage 3–5。
