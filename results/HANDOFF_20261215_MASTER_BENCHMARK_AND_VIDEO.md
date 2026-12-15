# SA-SRM-MPC 风险对比总基准与演示视频交接文档（2026-12-15）

> **用途**：接续 [HANDOFF_20261214_RISK_COMPARISON.md](HANDOFF_20261214_RISK_COMPARISON.md)，汇总本轮已完成的目录重构与 `results/` 瘦身、核心求解器漏洞修复、`recheck_remaining_plan` 基线解耦、累计 **312+ 轮** Gazebo 闭环对比与内部消融实验结果、论文主图与总报告，以及下一阶段（导师演示视频录制、Git 冻结提交与可选收尾）的清晰接手路线。

---

## 一、仓库当前状态与环境约定

- **工作区**：`/home/changes/Research/SA_SRM_MPC`
- **Git 状态**：
  - `HEAD = 2ef7e967`（`main`，“`chore(results): archive and remove 135 redundant dev experiment dirs (Option A)`”）；父提交 `9cc91d38` 完整保留历史记录；
  - 仓库外已验证归档包：`/home/changes/Research/SA_SRM_MPC_results_archive_20261214.tar.gz`（2.083 GB，135 目录 / 42,703 项，`gzip -t` + SHA-256 校验通过，清单见 `.manifest.txt`）；
  - **4 个受追踪文件存在精准外科手术修改（`+68 / -7` 行，AB1 权重零改动，677/677 单测全通过，待确认后提交）**：
    1. `integration/solver.py`（+28/-1）：修复两处高不确定度漏洞——① 当迎面障碍物速度超过机器人限速、原地刹车必违背 `d_min` 且存在比刹车安全 ≥ 5 cm 且满足 `hard_gap` 的主动脱离解时，将不可达的全视野 3 步硬储备回落至 `d_min`（常态 0 ms 开销）；② Bug 1A：当初始种子 `x0` 不可行时，不再因目标值高于不可行 `x0` 而丢弃合法可行的 SLSQP 迭代解。
    2. `sa_srm_mpc_ros/sa_srm_mpc_ros/srm_shadow.py`（+31/-4）：彻底解耦 `recheck_remaining_plan`——当 `config.get('baseline')` 存在时，5 个基线各自使用其论文对应的方向高斯 / 场景 / CVaR / Cantelli 安全边界，不再共用 SA-SRM 的 $\chi^2$ 气泡；`SA_SRM_MPC` 行为 100% 不变。
    3. `integration/settings.py`（+4/-1）与 `risk/monte_carlo.py`（+5/-1）：支持 `theta_min == theta_max`（用于固定 $\theta \equiv 0$ 与 $\theta \equiv 5$ 消融变体），对正常 `theta_min < theta_max` 零影响。
  - **未追踪的新增资产**：
    - `benchmarks/risk_measures/`（880 KB）：完全自包含的 6 基线 + 3 内部消融基准框架（内置 `configs/AB1_synergy_mid/`、`risk_baselines/`、`posthoc_metrics.py`、`posthoc_hold.py`、`build_mpc_roots.py`、`run_benchmark.py`、`analyze_benchmark.py`、`analyze_paper_master.py`、`forensics_crossing_4402_4403.py`、`audit_results_storage.py`、56+ 项专项单测）。
    - `paper_results/risk_comparison/`（4.9 MB）：轻量论文定稿目录，含 `PAPER_MASTER_REPORT.md`、`FINAL_REPORT.md`、`CROSSING_4402_4403_FORENSICS.md`、`RESULTS_CLEANUP_PLAN.md`、全套 CSV/JSON 表格与 **11 张已视觉核验的 220-DPI 论文高清图**。
    - 原始 Gazebo 实验证据（均位于 `results/`，总计 ~2.0 GB）：
      - `results/89_risk_measure_comparison/`（154 MB，Exp 89 标准 36 轮）
      - `results/90_multiseed_and_stress_comparison/`（434 MB，Exp 90 标准 54 轮 + 1 轮 Groot 耗时复测 + 旧 18 轮单种子压力）
      - `results/91_occlusion_risk_comparison/`（108 MB，Exp 91 `occlusion` 30 轮含 8 s post-goal-hold）
      - `results/92_moderate_degradation_72/`（406 MB，Exp 92 中高压 `0.025 m / 0.08 s` 60 轮解耦基线 + 12 轮修复前 SA-SRM 对照）
      - `results/92_moderate_sa_srm_fixed/`（51 MB，修复后 `SA_SRM_MPC` 中高压 12 轮）
      - `results/93_stress_multiseed_72/`（682 MB，Exp 93 高压 `0.04 m / 0.12 s` 72 轮多随机种子，全部 6 方法统一使用修复+解耦代码）
      - `results/94_sa_srm_ablation_moderate_36/`（154 MB，Exp 94 内部 3 消融变体 `SRM_Fixed_Low` / `SRM_Fixed_High` / `SA_SRM_NoClosing` 中高压 36 轮）
- **ROS2 环境**：运行 Gazebo / ROS 单测前依次 source：
  1. `/opt/ros/humble/setup.bash`
  2. `/home/changes/Research/perception_ws/install/setup.bash`
  3. `/home/changes/Research/SA_SRM_MPC/runtime_ros/install/setup.bash`
  （`runtime_ros/install/sa_srm_mpc_ros` 已通过 `.egg-link` 指向源码，改 Python 无需重新 `colcon build`。）
- **Codex 协作规则**：常规任务用 `gpt-6.1-terra · high`；**不要使用 `gpt-6.2-astra`**（需要 astra 用 6.3 不用 6.2）；长耗时 Gazebo 串行跑批/录屏建议本地 CPU 隔离直接跑，省 Codex token 且保 RTF = 1.000。

---

## 二、已完成的核心成果（无需重做）

### 1. 全量验证单测
- `tests/` + `sa_srm_mpc_ros/test/` + `benchmarks/risk_measures/tests/test_risk_baselines.py`：**677/677 全部通过，0 失败**（含不可达储备回落与 Bug 1A 专项回归单测、5 基线解耦 `recheck` 参数化单测及 9 根 `ShadowEngine` 子进程探针）。

### 2. 四档退化 264 轮主对比（详见 `paper_results/risk_comparison/PAPER_MASTER_REPORT.md`）
覆盖 6 个方法（5 个文献基线对比 **`SA_SRM_MPC`**）× 四档感知退化（`Nominal n=3`、`Mild 0.01m/0.05s n=12` + `occlusion n=5`、`Moderate 0.025m/0.08s n=12`、`Stress 0.04m/0.12s n=12`）：

| 方法 | 总安全 (44轮) | 中高压 (12轮) 安全 / 到达 / 最差柱·墙距 / P95 | 高压 (12轮) 安全 / 到达 (s) | 总到达均值 ± SD (s) | 总 P95 均值 (ms) |
|---|---:|---|---|---:|---:|
| **`SA_SRM_MPC`** | **37/44 (#1)** | **12/12** · **24.80 s** · **+0.386 / +1.258 m** · **46.7 ms** | **5/12 (#1)** · **41.81 (#1)** | **26.76 ± 10.39 (#1)** | 43.81 |
| `Zhu2019_CC_MPC` | **37/44** | 12/12 · 28.03 s · +0.352 / +0.637 m · 42.3 ms | 5/12 · 52.79 | 29.77 ± 17.37 | 39.84 |
| `Hakobyan2019_CVaR_MPC` | 36/44 | 12/12 · 23.89 s · +0.331 / +1.617 m · 67.2 ms | 4/12 · 46.42 | 28.70 ± 14.36 | 55.30 |
| `Hakobyan2023_DR_MPC_a80` | 36/44 | 12/12 · 31.20 s · +0.432 / +0.245 m · 60.2 ms | 4/12 (6C/4T) · 47.37 | 31.32 ± 12.49 | 52.53 |
| `Groot2021_S_MPCC` | 30/44 | 12/12 · 41.88 s · +0.130 / +0.677 m · 78.1 ms | 1/12 (9C/10T) · 52.84 | 34.82 ± 11.95 | 69.04 |
| `Hakobyan2023_DR_MPC` (α=0.95) | 25/44 | 8/12 (4T) · 51.44 s · +0.186 / +0.193 m · 77.5 ms | 1/12 (1C/11T) · 79.08 | 43.56 ± 18.46 | 63.85 |

- **关键结论**：多随机种子下 `SA_SRM_MPC` 稳居综合第 1（总安全 37/44 并列最高、总到达 26.76 s 全场最快；中高压+高压 $N=24$ 配对 Wilcoxon + Holm 显著快于 `Groot2021`/`Hakobyan2023`/`Hakobyan2023_a80`，SLSQP 与 P95 显著优于除 `Zhu2019` 外全部 4 基线；`Hakobyan2023_a80` 在高压 12 轮跌至 4/12 含 6 碰 4 超时）。

### 3. 内部组件消融 48 轮（`moderate 0.025m/0.08s`，完全配对）
- **`SA_SRM_MPC`（完整版）在 7/7 项核心指标上全线压倒 3 组消融变体**：12/12 安全、24.80 s 最快、柱净距 +0.386 m（`NoClosing κ=0` 降至 +0.272 m）、墙距 +1.258 m（`NoClosing` 0.806 m、`Fixed_High θ≡5` 0.405 m 且 1 次 `-0.094 m` 碰撞）、真值风险 6.11 最低、SLSQP 99.8% 最高（显著高于 `Fixed_High` $p_{\text{Holm}}=0.0278$）、P95 46.7 ms 最快。

### 4. 已视觉核验的核心论文主图（均位于 `paper_results/risk_comparison/figures/`）
- `fig_master_1_degradation_4level.png`（四档退化 2×2 主曲线）
- `fig_master_2_moderate_72.png`（中高压 72 轮到达分布、柱/墙净距、效率–算力帕累托）
- `fig_master_3_stress_72.png`（高压 72 轮堆叠结果、到达分布、SLSQP/采纳率）
- `fig_master_4_internal_ablation.png`（内部 4 变体组件消融 1×3）
- `fig_master_5_theta_adaptation.png`（实时 $\sigma_{\max}(t) \to \theta(t) \to$ 速度/净距机制时序图）
- `fig_forensics_crossing_4402_4403.png`（`crossing 4402/4403` 相位分岔取证图）
- 以及原四场景汇总图 `fig1_multiseed_distributions.png` ～ `fig5_trajectories_stress_3scenes.png`

---

## 三、下一阶段待办事项

### 1. 录制导师汇报用 RViz + Cost HUD 对比演示视频（当前最高优先级）
- **目标场景**：`crossing`、`dual`、`mixed`（推荐优先录 **`Moderate 0.025 m / 0.08 s`** 工况，例如种子 `6401 / 6501(或6503) / 6601`，视觉反差极大且全部流畅清晰；具体选 **2×3 六方法同屏** 还是 **2×2 四强同屏（SA-SRM / Zhu2019 / Hakobyan2019 / Hakobyan2023_a80）**，先向用户确认）。
- **可复用管线**：
  - `tools/scene_video/record_rviz_scenes.py`、`view_session.py`、`x11_layout.py`；
  - Git 历史 `9cc91d38` 中已验证过的原生 HUD 录制与拼接脚本：`git show 9cc91d38:results/86_ab1_native_hud_videos/record.py` 与 `package_videos.py`。
- **交付验收**：确保每条 mp4 视频时长完整、画面清晰、RViz + HUD 文字无遮挡/截断，并抽帧用 `read_file` 视觉核验后存入 `paper_results/risk_comparison/videos/`（或 `results/95_advisor_comparison_videos/`）。

### 2. Git 冻结提交与 `.gitignore` 整理（中优先级）
- 审阅并提交 4 个核心源码修复文件、`benchmarks/risk_measures/` 与轻量 `paper_results/risk_comparison/`；
- 在 `.gitignore` 中忽略大体积原始 `results/89_*` ～ `results/95_*` 原始试验日志（或按用户要求选择性追踪），避免把数 GB `.jsonl` 日志再次塞进 Git 对象库。

### 3. 可选收尾（按投稿档次由用户拍板）
- 若追求四档退化 100% 同一代码版本零版本差异，可用修复+解耦版重跑 `Standard (0.01 m / 0.05 s)` 的 `crossing/dual/mixed` 72 轮（约 35 分钟）并重新运行 `python3 benchmarks/risk_measures/analyze_paper_master.py`；
- 如需进一步支持论文写作，可基于 `PAPER_MASTER_REPORT.md` 与 5 张主图直接输出 IEEE LaTeX 实验章节草稿与表格代码。
