# SA-SRM-MPC 风险标准对比实验交接文档（2026-12-14）

> **用途**：接续 [HANDOFF_20261209.md](HANDOFF_20261209.md)，总结四篇风险度量对比论文的复现部署、109 轮 Gazebo 闭环对比试验结果、现存未解决问题以及下一阶段（目录重构 + `occlusion` 场景补齐 + 高压统计强化）的明确接手路线。

---

## 一、仓库当前状态与保护规则

- **工作区**：`/home/changes/Research/SA_SRM_MPC`
- **Git 状态**：`HEAD = 9cc91d38`（`main`，“调整参数，达到目标要求”）；**主仓库全部受追踪文件零改动**（`git diff --exit-code == 0`），仅存在两个未追踪的新实验目录：
  - `results/89_risk_measure_comparison/`（四篇基线核心实现、38 项单测、6 个隔离 `mpc_roots/`、首轮 36 轮标准对比）
  - `results/90_multiseed_and_stress_comparison/`（54 轮多随机种子扩展 + 18 轮高压测试 + 1 轮 Groot 耗时复测 + 4 张 220-DPI 论文图 + `FINAL_REPORT.md`）
- **参考 PDF 与源码**：
  - 四篇论文 PDF：`/home/changes/Research/Risk/{Zhu2019,Groot2021,Hakobyan2019,Hakobyan2023}.pdf`
  - 对应官方参考 GitHub 仓库：
    - Zhu 2019：`https://github.com/tud-amr/mrca-mav`
    - Hakobyan 2023：`https://github.com/CORE-SNU/DR-Risk-Map`
    - de Groot 2021+：`https://github.com/tud-amr/mpc_planner`、`https://github.com/oscardegroot/scenario_module`
    - Hakobyan 2019：无官方公开源码，严格按论文公式复现
- **ROS2 环境**：运行 Gazebo 前依次 source：
  1. `/opt/ros/humble/setup.bash`
  2. `/home/changes/Research/perception_ws/install/setup.bash`
  3. `/home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash`
- **Codex 协作规则**：主力使用 live 可用模型 `gpt-6.1-terra · high`；**不要使用 `gpt-6.2-astra`**（用户明确要求需要 astra 场景用 6.3 不用 6.2；若 Codex 额度耗尽由主模型直接接管）。长耗时 Gazebo 串行跑批建议直接用本地后台 `run_command` 跑，省 Codex token 且避免单步超时。

---

## 二、已经完成的工作（无需重做）

### 1. 四篇论文风险度量忠实复现与 6 个隔离 `mpc_roots/`
全部位于 `results/89_risk_measure_comparison/`，严格共用 `results/85_triple_ratio_and_bubble_tuning/mpc_roots/AB1_synergy_mid`（与 `results/88/.../N0_AB1_anchor` 数值 100% 相同）的动力学、`config.yaml`（`goal_weight=8`, `R=[0.05,0.06]`, `D=[0.1,0.12]`, `T=2.0 s, N=20, dt=0.10 s, v_max=0.28 m/s`）、静态墙体护栏、近墙/近终点初值与 SLSQP 求解底座，仅替换动态障碍物风险模块：

| `mpc_root` 名称 | 对应论文 / 源码 | 核心风险标准与实现要点 |
|---|---|---|
| `SA_SRM_MPC` | 本方法（`AB1_synergy_mid`） | 不确定性自适应指数谱风险 $\theta(\sigma)$ + 相对接近速度耦合损失 + 软化 $\chi^2$ 安全约束 |
| `Zhu2019_CC_MPC` | Zhu & Alonso-Mora 2019 (`mrca-mav`) | 方向投影高斯机会约束（$\delta_o=0.03$）+ `mrca-mav` 排斥势场，解析梯度 |
| `Groot2021_S_MPCC` | de Groot et al. 2021 (`scenario_module`) | Algorithm 2（$S_k=53050, R=50, l=150, \epsilon=0.0111$）+ 奇异值下界认证外壳剪枝/近核全集回退 + 2D 半空间多边形裁剪 |
| `Hakobyan2019_CVaR_MPC` | Hakobyan et al. 2019 | 圆形障碍物精确集合距离 + 顺序统计量 SAA-CVaR（$\alpha=0.95,\delta=0.02\text{ m}, N_k=64$），与 Rockafellar-Uryasev LP 等价至 $10^{-11}$ |
| `Hakobyan2023_DR_MPC` | Hakobyan & Yang 2023 (`DR-Risk-Map`) | Theorem 1 SDP (15) 精确 2D Cantelli 椭圆零间隙求解（与 Schur 补直接优化误差 $<10^{-4}$，无 NN 拟合误差），论文默认 $\alpha=0.95,\theta=0.01$ |
| `Hakobyan2023_DR_MPC_a80` | Hakobyan & Yang 2023 走廊标定对照 | 同上，标定为 $\alpha=0.80,\theta=0.05$（$\sqrt{\alpha/(1-\alpha)}=2.0$ 匹配 4 m 走廊尺度） |

- **离线验收**：`python3 -m pytest -v results/89_risk_measure_comparison/tests/test_risk_baselines.py` **38/38 全通过**（含全 40 维控制变量解析梯度、数学等价、近墙/近终点护栏及 6 根 `ShadowEngine` 子进程实时耗时验证）。

### 2. 109 轮 Gazebo 闭环对比试验与论文级图表（100% 完整真值支持，`RTF=0.999–1.000`）
- **Exp 89**（[results/89_risk_measure_comparison/REPORT.md](89_risk_measure_comparison/REPORT.md)）：36 轮标准对照（6 方法 × `crossing/dual/mixed` × `nominal` + 1 种子 `impaired`）。
- **Exp 90**（[results/90_multiseed_and_stress_comparison/FINAL_REPORT.md](90_multiseed_and_stress_comparison/FINAL_REPORT.md)）：
  - **90 轮标准多随机种子对照**（每方法 15 轮 = 3 `nominal` + 12 `impaired`，种子 `4401–4404 / 4501–4504 / 4601–4604`）+ 配对 Wilcoxon & Holm-Bonferroni 检验；
  - **18 轮高不确定度压力对照**（`0.04 m / 0.12 s`，种子 `5401/5501/5601`，每方法 3 轮）；
  - **1 轮 Groot 无干扰耗时独立复测**（77.40 ms vs 原先导 77.36 ms，排除 CPU 干扰）；
  - **4 张 220-DPI 论文级高清图**（位于 `results/90_multiseed_and_stress_comparison/figures/`，均已视觉验收无文字重叠）。

#### 关键量化汇总（详见 `results/90_multiseed_and_stress_comparison/standard_90_summary_by_method.csv` & `stress_18_summary_by_method.csv`）

| 方法 | 标准 90 轮安全 | 标准到达均值 (s) | 标准最差净距 (m) | 标准 P95 (ms) | 压力 18 轮安全 (C/T) | 压力到达均值 (s) | 压力 SLSQP (%) | 108 轮总安全 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **`SA_SRM_MPC`** | **15/15** | **20.80** (中位 19.59) | 0.191 | **42.30** | **2/3** (1/0) | **47.56** | **71.6%** | **17/18** |
| `Zhu2019_CC_MPC` | **15/15** | **19.33** (中位 19.33) | 0.268 | **35.97** | **1/3** (1/1) | 65.67 | 60.3% | 16/18 |
| `Hakobyan2019_CVaR_MPC` | **15/15** | 21.48 (中位 19.42) | 0.276 | 60.76 | **2/3** (1/0) | **45.19** | 52.0% | **17/18** |
| `Hakobyan2023_DR_MPC_a80` | **15/15** | 26.88 (中位 20.16) | **0.357** | 54.76 | **2/3** (**0**/1) | 57.09 | 58.0% | **17/18** |
| `Groot2021_S_MPCC` | 12/15 | 31.49 (中位 28.86) | -0.088 | 77.60 | **0/3** (2/3) | — | 19.9% | 12/18 |
| `Hakobyan2023_DR_MPC` ($\alpha=0.95$) | 11/15 | 44.77 (中位 40.80) | -0.100 | 66.15 | 1/3 (**0**/2) | 69.53 | 41.3% | 12/18 |

- **配对 Wilcoxon + Holm-Bonferroni（$N=15$）**：`SA_SRM_MPC` 到达时间显著快于 `Groot2021` ($p_{\text{Holm}}=0.0003$)、`Hakobyan2023 α=0.95` ($0.0010$)、`Hakobyan2023 α=0.80` ($0.0251$)；Worker P95 显著快于除 `Zhu2019` 外全部 4 个基线 ($p_{\text{Holm}}=0.0003$)。

---

## 三、尚未解决的问题与下一阶段优先事项

### 1. 仓库目录整理与 `results/` 瘦身（高优先级）
- **现状**：`results/` 下已堆积 **161 项、7.2 GB**，且可复用的基线对比代码与 109 轮原始 JSONL 日志混放在 `results/89_...` 与 `results/90_...` 中。
- **建议动作**：
  - 将四篇基线对比代码（`risk_baselines/`、`tests/`、`build_mpc_roots.py`、统一运行与分析脚本）抽离到独立顶层目录 `benchmarks/risk_measures/`；
  - 将论文定稿表格与高清图抽离到轻量目录 `paper_results/risk_comparison/`；
  - 将 `results/` 下历史 1–88 轮过程性调试目录安全归档到 `results/_archive_dev/` 或仓库外备份路径（保留 58/85/88 里程碑引用，严禁删数据）。

### 2. 补齐 `occlusion`（遮挡）场景对比验证（高优先级）
- **原因**：原 58 标准为四场景（`crossing / dual / mixed / occlusion`，其中 `occlusion` 含 8 s 到达保持与真实遮挡 `coasting` 协方差急剧膨胀），本轮对比只跑了前三个场景。
- **科研价值**：`occlusion` 无需人为注入极端噪声就能自然触发预测不确定度 $\sigma$ 激增，是对比 `SA_SRM_MPC` 自适应 $\theta(\sigma)$ 与 `Zhu2019 / Hakobyan2019 / Hakobyan2023` 最具说服力的标准场景（建议同样跑 1 `nominal` + 4 `impaired` 种子 `4701–4704`，共 30 轮，约 15 分钟）。

### 3. `SA_SRM_MPC` 在 `crossing` 的偶发同伦绕行分岔（需查明/说明）
- **现象**：虽然 `SA_SRM_MPC` 在 `crossing` 5/5 全部安全到达，但种子 `4402` 和 `4403` 出现了约 25–26 s、178° 的回转绕行（导致标准均值到达时间 20.80 s 略慢于 `Zhu2019` 的 19.33 s），而相同参数的 `N0_AB1_anchor` 在 Exp 88 的 `4401–4404` 全部稳定在 19.2 s 左右。
- **根因假设**：实时 ROS2/Gazebo 调度相位微小抖动使初始帧跨越了「丝滑后绕（19 s）」与「回转绕行（25 s）」的局部最优分岔边界。建议新对话核查 `4402/4403` 首帧轨迹与 `controller.jsonl`，确认是偶发调度分岔还是特定因素，并在论文分析中如实说明。

### 4. 高压退化工况样本扩充（中优先级，按论文需求决定）
- **现状**：高压退化工况（`0.04 m / 0.12 s`）已清晰拉开 `SA_SRM_MPC`（2/3 安全、0 超时、71.6% SLSQP）与 `Zhu2019`（1/3 安全、`mixed` 超时停滞 72 s）、`Groot2021`（0/3 安全）的差距，但目前每场景仅 1 个种子（每方法 3 轮），无法做高压配对统计检验。
- **建议**：若论文需要把高压退化作为独立主实验表，可扩至每场景 3–4 个种子（或增补一档中高压 `0.025 m / 0.08 s`）。

### 5. 两个已知的方法学边界（写论文时需明确声明或按需解耦）
- `sa_srm_mpc_ros/node.py` 的 `retained_plan_recheck`（仅在求解失败/超时尝试沿用旧计划时触发）仍使用 SA-SRM 的不确定性气泡；标准工况下绝大多数方法触发为 0，但在高压工况下部分方法有 1–4 次触发。如需彻底“纯数学孤立”，可在独立 `benchmarks/` 框架下解耦该复核逻辑。
- 可选收尾：为导师组会录制 1 组同场景并排 RViz+HUD 对比演示视频（如 `dual impaired` / `occlusion` / `mixed stress`）。

---

## 四、新对话一键启动提示词

开新对话后直接复制以下内容即可无缝接手：

> 请先阅读 `/home/changes/Research/SA_SRM_MPC/results/HANDOFF_20261214_RISK_COMPARISON.md` 以及 `results/90_multiseed_and_stress_comparison/FINAL_REPORT.md`，核对当前 git 状态与目录结构。接下来请按优先级推进：
> 1. 先把对比实验代码抽离到独立顶层目录 `benchmarks/risk_measures/`、精简定稿到 `paper_results/`，并给出 `results/` 历史目录的安全归档方案（确认后再移动）；
> 2. 补跑标准第 4 场景 `occlusion`（含 8 s post-goal-hold，1 nominal + 4 impaired 种子 `4701–4704`，6 方法共 30 轮）并合并进完整四场景统计与论文图表；
> 3. 排查 Exp 90 中 `SA_SRM_MPC` 在 `crossing` 种子 `4402/4403` 出现 25–26 s 回转的原因，以及按需决定是否扩充高压多随机种子和录制对比视频。
> （指挥 Codex 时若需用到 astra 模型用 6.3 不要用 6.2，常规任务用 `gpt-6.1-terra · high`，额度耗尽由你继续执行。）
