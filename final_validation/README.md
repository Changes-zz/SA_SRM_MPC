# 最终验收与最小机制验证

本目录只增加验收工具，不改写 Stage 1–5 核心实现、原测试、原配置或既有结果。对应本轮数据：`results/final_acceptance_20261102/`；总报告：`FINAL_ACCEPTANCE_REPORT.md`。

## 事先确定的实验协议

- 使用原 `integration_config.yaml` 的 `crossing`、`moving_ahead` 两场景、初值和严格匀速障碍物。
- 测量种子 20261031、采样种子 20261032；位置观测标准差 0.05 m；Δt=0.1 s、N=20、M=64。
- 完整组：原算法，λ_R=2，θ 只按原 σ 自适应。
- A 对照：仅 λ_R=0。动态安全约束、协方差裕量、Slack、近端保护和回退均保留。
- B 对照：仅 θ 固定为 2.5，预先取原 [0,5] 的中点；λ_R=2 及所有其他参数保持原值。
- 不新增场景、不搜索参数、不挑选种子；完整组复用于 A/B，只执行 2×3=6 次闭环。
- 到达/碰撞/最大步数分别终止。公平性在各组共同时间前缀上逐元素精确核验真值、观测、KF 预测、协方差和样本；不把先到达组继续人为运行。
- 对照组的到达、碰撞或回退差异本身就是实验结果，不能据此修改对照组。完整组若未通过原阶段门槛则停止。

## 固定 θ 的隔离实现

`experiment.FixedThetaSolver` 只在验收脚本的局部工厂替换中使用。先调用原 `prepare_context`，保留同一份四维联合样本、均值、协方差及 σ，再生成常数 θ 和原公式的谱权重；两数组保持只读。不修改原 `adaptive_theta` 对 θ_max>θ_min 的合法性要求。

全组和 λ_R=0 组调用原模拟器和原求解器；固定 θ 组复用原求解器的其余全部逻辑。工厂替换在一次顺序运行结束后立即恢复，不使用并行仿真。
λ_R=0 组仍计算风险供离线记录，不代表删除风险计算开销；固定 θ 适配也包含先生成原上下文再替换权重的少量开销。因此本实验不用于宣称某机制计算加速。

## 复现

从项目根目录运行，输出目录应使用一个新名称。原始保护清单继续核验开发前的 525 个非缓存文件，新增验收工具另有源码哈希。

```bash
mkdir -p results/final_acceptance_replay
MPLCONFIGDIR=/tmp/sa_srm_mpc_matplotlib python3 -m pytest -q \
  --junitxml=results/final_acceptance_replay/tests.xml
MPLCONFIGDIR=/tmp/sa_srm_mpc_matplotlib python3 final_validate.py \
  --output results/final_acceptance_replay \
  --tests results/final_acceptance_replay/tests.xml \
  --manifest results/final_acceptance_20261102/preservation_manifest.json
python3 -m final_validation.diagnose results/final_acceptance_replay
```

若测试失败，应停止，不执行后一条命令。入口也会再次检查测试 XML。
入口先在副本上重跑原 Stage 1–5 数值核验，再运行最小对照。异常写入 `final_gate.json` 与 `failure_traceback.txt`，不继续后续场景。已有 `protocol.json` 的输出目录拒绝覆盖。
绘图和保存文件均在每次计时结束后执行，避免污染流水线计时。平均流水线包括 KF、预测、采样、求解、解检查和内存记录；求解时间是原 IntegratedSolver 从上下文准备至解检查的墙钟时间。

## 指标定义

- 最小间距：机器人圆与障碍物圆的实际表面间距；逐执行区间求相对线段最近点，包含帧间碰撞检查。
- 到达时间：同时满足位置误差≤0.1 m、速度≤0.05 m/s 的离散仿真时间；未到达时 `arrival_seconds=null`，不把最大时长当作到达时间。
- 路径长度：全部实际机器人执行线段长度之和。
- 控制变化：分别累计 Σ|Δa|、Σ|Δω|，并保存 Σ(Δa)²、Σ(Δω)²；第一项相对初始上一实际输入计算。a 和 ω 的不同单位不混合相加。
- 求解失败：`raw_solver_failures` 为 SLSQP 非成功次数；`successful_solver_guard_rejections` 为成功解被近端保护拒绝次数；`fallback_count` 为两者之和。原 summary 的 `solver_failures` 是回退总数，保留原字段并明确其口径。
- 时间：报告均值、P95、最大值及超过 Δt=100 ms 的周期数；没有硬实时保证。单次顺序测时受主机负载等影响，不是显著性检验。
- 公共风险评分：图中两条已保存计划都使用同一时间的完整组自适应权重和相同样本离线重算，避免直接比较不同 θ 定义下的分数。只画共同时间段；该值不是碰撞概率，且不同机器人状态下的计划比较不等同于相同状态的反事实最优控制。
- 活跃约束比例：离线统计松弛后几何约束残差≤1e-4 的比例；不是新增求解器容差。

## 输出

- `protocol.json`：场景、种子、固定 θ 和机制开关的事前声明。
- `baseline_tests.*`：原 158 项重新回归；`harness_tests.*`：新增工具测试；`final_tests.*`：合并测试。
- `archive_audit/`：既有结果的核验副本与本轮重算记录，原结果不变。
- `comparisons/<scene>/<variant>/`：原始 `closed_loop.npz`、完整逐周期记录、配置、场景、实验开关、独立数值核验、指标和诊断 CSV。
- `metrics.csv/json`：六次运行完整指标；`fairness.json`：四组配对公平性核验；`numerical_audits.json`：六次数值审计。
- `A/B_*_trajectory.png`、`A/B_*_curves.png`：两组×两场景共八张图。
- `final_gate.json`：工具、原文件保护和数值核验的总状态，不要求完整算法优于对照组。
- `validation_provenance.json`：新增工具源码及本轮测试 XML 哈希。
- `mechanism_diagnostics.json`、`diagnostic_provenance.json`：对已有完整组计划的固定 θ 离线重评分、交互期间的 σ/θ 与损失离散度；不是新增闭环实验。
- `WORK_LOG.md`：工作和停止记录；`preservation_manifest.json`：开发前全部既存非缓存文件哈希。
