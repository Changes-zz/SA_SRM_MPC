# Stage 4–5：集成与逐阶段验证

本轮通过新增文件集成已有模块。原 main.py、prediction_main.py、risk_main.py、所有 Stage 1–3 模块、配置、测试、文档和结果均不修改。
原文件哈希清单位于 stage45_work/preservation_manifest.json，共 434 个文件。
任务书没有 Stage 6，用户已明确本轮不执行 Stage 6。

## 新增入口

```bash
cd /home/changes/科研/SA_SRM_MPC
python3 integrated_main.py --output results/my_stage4_run --animate
python3 -m pytest -q --junitxml=stage45_work/my_tests.xml
python3 tools/verify_stage4_results.py results/my_stage4_run \
  --tests stage45_work/my_tests.xml \
  --manifest stage45_work/preservation_manifest.json
```

不传 --scene 时运行 integration_config.yaml 的全部场景。单场景运行可用于调试，但不能通过要求完整场景集合的正式 Stage 4 gate。
非空输出目录拒绝覆盖。已有依赖足够，不需要修改 requirements.txt。

Stage 5 入口必须先读取 passed=true 的 Stage 4 gate，并检查原文件和 Stage 4 冻结源文件：

```bash
python3 stage5_validate.py --output results/my_stage5_run \
  --tests stage45_work/my_tests.xml
```

Stage 5 验证范围由新 stage5_config.yaml 声明；本轮结果见 results/stage5_validation。

## 每个控制周期的实际数据流

```text
当前位置、上一实际控制输入
   + 动态障碍物二维带噪位置观测
       ↓
原 ObstaclePredictor 更新、预测 N 步完整联合 Gaussian
       ↓
原 prepare_risk_context 生成四维联合样本和 σ/θ/谱权重
       ↓  本周期内固定，只读复用
新增 IntegratedSolver：SLSQP 优化控制序列和非负 slack
       ↓
通过求解状态、可行性和近端防护检查后执行第一步输入
失败或近端保护触发 → 最大可行制动、零角速度、清除 Warm Start
       ↓
机器人及障碍物推进 Δt，记录数据，再次观测和求解
```

真值只用于生成位置观测和事后的轨迹/碰撞审计。求解器接口只接收机器人状态、目标、上一实际控制、滤波预测和随机数生成器，不接收真实未来障碍物轨迹。
测量和风险采样使用两个独立 RNG；每周期仅准备一次风险上下文，不在目标函数或 Jacobian 中采样。

## 模块

| 新文件 | 作用 |
|---|---|
| integration/settings.py | 读取独立集成设置，将原 Config 深拷贝后作内存级适配，不写原 YAML |
| integration/evaluation.py | 原风险公式的批量适配、机器人 rollout 灵敏度、完整目标和约束及分段导数 |
| integration/solver.py | 带风险和 slack 的 SLSQP、Warm Start、解检查和制动回退 |
| integration/simulation.py | 位置观测 → KF → 风险 → MPC → 执行闭环、逐周期保存 |
| integration/plots.py | 复用原 Viewer，新增障碍物、滤波预测、区域和风险/松弛量曲线 |
| integration_config.yaml | 全部集成初始试验参数和 Stage 4/5 验收阈值 |
| integrated_main.py | Stage 4 独立运行入口 |
| tools/verify_stage4_results.py | 从磁盘独立重算和正式 gate |
| stage5_config.yaml | 重复实验和随机种子验证集合 |
| stage5_validate.py | Stage 5 稳定性和性能 gate |

## 数学对应

机器人模型和 Goal/Control Cost 直接调用原 Stage 1 实现。目标函数为：

```text
J = J_goal + J_control + lambda_R * J_risk + lambda_s * sum(slack**2)
J_risk = sum_over_time_and_obstacles(SRM)
```

没有 Terminal Cost。机器人未来速度从 v、ψ 转为 [v cosψ, v sinψ] 后参与原 Random Loss。
批量适配与原 Stage 3 逐步 evaluate_candidate 的 Loss/SRM 已做数值一致性测试和逐周期重算。
解析分段导数通过中心差分核验，计算中没有平滑或替换排序、max、Sigmoid 等既定公式。
SLSQP 仍是局部非凸优化，未加入全局最优保证。

每障碍物、每预测步使用：

```text
||p_R - mu_O|| >= r_R + r_O + d_min + b - s
b = sqrt(chi2(df=2,1-delta) * lambda_max(Sigma_position))
s >= 0
```

优化变量包含 2N 个控制量和 No*N 个 slack。输入、未来速度及几何约束有对应边界/Jacobian。
原 Warm Start 的控制序列左移，slack 同步左移，并以当前预测修复初猜可行性。
首个 Δu 始终相对上一周期实际执行输入，包括回退。

## 初始试验参数与验收范围

保留 Δt=0.1 s、N=20、M=64 和原速度/加速度/角速度限制。
θ_min=0、θ_max=5、σ_ref=0.5；lambda_R=2、lambda_s=5000、d_min=0.1 m、delta=0.1。
上述未指定参数均集中于 integration_config.yaml，属初始试验设置。
位置测量标准差 0.05 m；滤波加速度标准差 0.05 m/s²；真实障碍物严格匀速。

近端防护拒绝下一步 slack>0.02 m 或预测均值表面间距<0.02 m 的解；失败时采用可行制动。
这不是对任意初值的防碰撞保证；受当前速度、Euler 更新和障碍物运动影响，制动不一定能避免已不可避免的碰撞。
SLSQP 内部试探点越界裁剪提示会保留，实际输出和执行计划另外做约束检查。

Stage 4 正式要求：完整场景均到达、执行区间最小实际表面间距非负、失败/回退比例≤5%、约束违反≤1e-6；
并检查超过 0.05 输入死区的相邻符号翻转比例≤35%。这些是提前声明的初始验收阈值，不是通用稳定性证明。
真实最小间距按机器人 Euler 线段与障碍物 CV 线段的相对最近点计算，能检查两个采样时刻之间的重叠。

Stage 5 另检查随机种子、重复性、参数传递、多个障碍物数学接口、防护与失败输入、Warm Start、旧文件保护和计算效率。
预先声明的初步性能要求：完整流水线平均每周期≤0.1 s，求解均值≤0.1 s，求解 P95≤0.25 s；不等于每周期都满足 100 ms 硬实时截止时间。

## 输出

每场景保存 closed_loop.npz，含真实轨迹、位置观测、KF 后验、完整未来均值/协方差、联合样本、σ/θ/权重、
控制/状态计划、slack、SRM 和实际区间表面间距。另保存 records.json、solver.csv、summary.json、配置、场景和源码哈希。
图表为 navigation.png、risk_and_safety.png；横穿场景可导出 navigation.gif。

stage4_gate.json 和 stage5_gate.json 的 passed 字段是阶段验收结果。任一正式 gate 未通过时不继续后续阶段。
用户要求的额度阈值以可查询窗口的剩余百分比为准；剩余低于 7% 时记录 WORK_LOG.md、未完成工作和恢复步骤后停止。
额度是离散检查，无法保证查询间隙其他聊天的并发消耗；本轮会在阶段间及长任务期间检查。
