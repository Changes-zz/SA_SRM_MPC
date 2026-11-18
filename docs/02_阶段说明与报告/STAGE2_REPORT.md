# Stage 2 开发与验收报告

日期：2026-10-28（Asia/Shanghai）。实现范围：任务书第三节 Module 1，以及第七节 Stage 2。

## 验收结论

Stage 2 通过：标准 Kalman Filter、Joseph 更新、未来 N 步联合状态预测和规定的数据接口均已实现，九组噪声试验全部通过。
完整测试为 **80 passed，0 failures，0 errors，0 skipped**：原有 Stage 1 测试 41 项，新 Stage 2 测试 39 项。
Stage 1 控制器、配置和原测试均未修改；没有接入 MPC 避障，也没有实现 Stage 3–5。

## 已实现内容

- environment/dynamic_obstacle.py：真实四维状态 [x,y,vx,vy]，严格匀速推进；传感器只生成二维带噪位置观测。
- prediction/kalman_filter.py：任务书规定的 A、H，标准预测、Kalman Gain、观测更新，Joseph 协方差更新；使用线性方程解代替显式逆。
- prediction/obstacle_predictor.py：位置观测接口；未来 τ=1…N 四维状态均值、完整联合协方差及位置/速度子量；预测不修改当前后验。
- prediction_config.yaml：所有 Stage 2 试验参数集中管理；默认 Δt=0.1 s、N=20。
- 独立仿真和记录：当前估计、所有时刻的未来预测、Kalman Gain、创新、协方差、真值/观测分离保存。
- 三类图表：真实/测量/估计/预测全局轨迹和数值曲线，局部未来轨迹与二维不确定性椭圆，Q/R 噪声敏感性对比。

本轮不修改 Stage 1 的目标函数。Stage 2 入口 prediction_main.py 不导入或调用 MPC；真实未来位置仅在滤波运行完成后的离线评分和图表中使用。

## 未规定参数的选择依据

任务书没有指定数值 Q、R，故采用简单的逐步独立随机加速度建模：G=[0.5Δt²I; ΔtI]，Q=σ_a²GGᵀ，R=σ_m²I。
默认 σ_a=0.05 m/s²、σ_m=0.15 m，得到：

```text
Q =
[[6.25e-08 0.00e+00 1.25e-06 0.00e+00]
 [0.00e+00 6.25e-08 0.00e+00 1.25e-06]
 [1.25e-06 0.00e+00 2.50e-05 0.00e+00]
 [0.00e+00 1.25e-06 0.00e+00 2.50e-05]]
R =
[[0.0225 0.    ]
 [0.     0.0225]]
```

初始先验均值为全零，P₀=diag(4,4,1,1)；它不从真值速度初始化。首次位置观测在 t=0 只执行修正，后续每次 update 先推进一步再修正。
真实初始状态 [-1,1,0.6,-0.2]，共记录 t=0…20 s 的 201 帧；观测随机种子为 20261028。
真实运动的过程噪声为零，所以默认小正 Q 是模型容差试验，Q=0 才与当前严格匀速真实过程匹配。
九组试验测量标准差为 [0.05,0.15,0.5] m，滤波加速度标准差为 [0,0.05,0.5] m/s²。
相同 R、不同 Q 使用相同观测序列，便于比较。

所有上述未指定数值和验收阈值均标注为初始试验参数。使用说明对离散加速度噪声模型的单位、时间索引和初始化有完整记录。

## 自动化测试与数值核验

按独立功能完成后立即测试：

| 功能批次 | 结果 |
|---|---:|
| 开发前 Stage 1 原测试 | 41 passed |
| KF 矩阵、手算预测/更新、Joseph 长序列、输入校验 | 14 passed |
| 未来 N 步接口、时间对齐、闭式传播、交叉协方差、非破坏性、边界情况 | 11 passed |
| 默认估计、九组噪声、数据保存、复现和噪声影响 | 13 passed |
| 独立 CLI、图表导出和防覆盖 | 1 passed |
| 最终全量回归 | 80 passed |

除单元测试之外，已从磁盘独立核验全部九组保存数据：

- 五类预测数组形状正确，完整状态/位置/速度子量一致；观测仅为 (T,2)。
- 均值与严格 CV 闭式表达一致，最大绝对误差 **1.78e-14**。
- 协方差与 A^τ P (A^τ)ᵀ + Σ A^i Q (A^i)ᵀ 一致，最大绝对误差 **3.55e-15**。
- 滤波逐步协方差另与 Gaussian conditioning 公式比较，独立检查 Joseph 结果。
- 所有后验及未来协方差对称；最小特征值 **6.96876e-08**，半正定检查通过。
- 保存的 RMSE 可从原始数组重算；完整配置、实际矩阵、随机种子和源码哈希均已保存并核验。

## 默认结果与噪声对比

主要指标在 t≥3 s 计算，误差定义为二维欧氏误差的均方根；全时段指标同时保存。

| 指标 | 默认结果 |
|---|---:|
| 测量位置 RMSE | 0.21546 m |
| KF 位置 RMSE | 0.05462 m |
| 位置 RMSE 改善比例 | 74.65% |
| KF 速度 RMSE | 0.01908 m/s |
| 两秒未来位置预测 RMSE | 0.08807 m |
| 含初始化过程的全时段位置 RMSE | 0.05996 m |
| 含初始化过程的全时段速度 RMSE | 0.10612 m/s |

| 场景 | 测量标准差 m | 滤波加速度标准差 m/s² | 测量位置 RMSE m | 估计位置 RMSE m | 速度 RMSE m/s | 末预测步位置 RMSE m | 通过 |
|---|---:|---:|---:|---:|---:|---:|---|
| default | 0.15 | 0.05 | 0.21546 | 0.05462 | 0.01908 | 0.08807 | True |
| rstd_0p05_astd_0 | 0.05 | 0 | 0.07182 | 0.01634 | 0.00445 | 0.02416 | True |
| rstd_0p05_astd_0p05 | 0.05 | 0.05 | 0.07182 | 0.02196 | 0.01263 | 0.04474 | True |
| rstd_0p05_astd_0p5 | 0.05 | 0.5 | 0.07182 | 0.03616 | 0.07087 | 0.17174 | True |
| rstd_0p15_astd_0 | 0.15 | 0 | 0.21546 | 0.04887 | 0.01326 | 0.07216 | True |
| rstd_0p15_astd_0p5 | 0.15 | 0.5 | 0.21546 | 0.08477 | 0.09076 | 0.25392 | True |
| rstd_0p5_astd_0 | 0.5 | 0 | 0.71820 | 0.16114 | 0.04285 | 0.23634 | True |
| rstd_0p5_astd_0p05 | 0.5 | 0.05 | 0.71820 | 0.16637 | 0.04513 | 0.24568 | True |
| rstd_0p5_astd_0p5 | 0.5 | 0.5 | 0.71820 | 0.21953 | 0.12638 | 0.44738 | True |

已人工检查默认真实/观测/估计/预测轨迹、速度收敛曲线、局部预测区域及噪声对比图。
预测未来位置符合估计速度外推；局部椭圆随预测时间增长。当前设置各向同性，因此位置椭圆表现为圆，是协方差结构的正常结果。
速度由初始零均值逐渐估计到真实速度附近，不能将初始化误差或观测噪声下的非零误差视为计算失败。

## Stage 1 保留和回归

开发前记录的 17 个原源码、配置和测试文件 SHA-256 均保持不变。
重新运行全部八个 Stage 1 场景，与 results/stage1_validated 的状态、控制输入、预测轨迹、目标和 dt 逐项比较：
**最大数值差 0**，全部到达且无求解失败。
原 Stage 1 验收材料保持原位，新回归数据另存 results/stage2_validated/stage1_regression。

## 发现的问题及适用范围

1. Q 越大并不意味着估计越准确。当前真值严格匀速，Q=0 结果优于较大 Q；默认小 Q 用于保留对模型偏差的容差，并非最优参数结论。
2. 位置不确定性“通常随预测时间增长”不是对所有合法协方差的定理。负的位置—速度相关性可导致短期下降，已用有效半正定协方差反例测试；当前九组试验的未来位置方差均非递减。
3. 3 s 预热用于区分初始化过程与后续估计，同时保存全时段指标；固定种子九组结果是功能验收，不是统计覆盖率证明。
4. 95% 椭圆是当前 Gaussian 模型下的二维位置区域，与速度曲线的一维边际区间不同；本轮没有将其作为避障约束或风险保证。
5. 观测接口采用等间隔完整数据。丢帧、不规则时间戳和非匀速真实轨迹不属于本轮验收场景。

## 复现与交付

```bash
cd /home/changes/科研/SA_SRM_MPC
python3 prediction_main.py --suite --output results/my_stage2_run
python3 main.py --suite --output results/my_stage2_run/stage1_regression
python3 tools/verify_stage2_results.py results/my_stage2_run --stage1-baseline results/stage1_validated --stage1-run results/my_stage2_run/stage1_regression
python3 -m pytest -q
```

- STAGE2_README.md：使用说明、接口、公式、初始化与参数选择。
- results/stage2_validated/acceptance.md、comparison.csv、suite_summary.json：九组结果。
- results/stage2_validated/default/prediction_overview.png、forecast_uncertainty.png：默认可视化。
- results/stage2_validated/noise_comparison.png：噪声组合对比。
- 各场景 prediction_data.npz、matrices.npz、CSV、配置及源码版本记录：回归数据。
- test_output.txt、test_results.xml、independent_verification.json、stage1_preservation.json：测试和保留证据。

Stage 2 到此停止，未进入 Stage 3。
