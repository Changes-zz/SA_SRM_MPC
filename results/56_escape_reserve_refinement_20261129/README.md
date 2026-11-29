# A+B 恢复包络修订与四场景验证（2026-11-29）

**失败候选归档，已撤回该包络起点修订。** 同种子先导通过，但独立重复的加噪dual、mixed均有负间隙，因此在正常crossing_01完成后停止，其余正常试验未跑。后续见[57求解表示验证](../57_dynamic_slack_condensation_20261129/README.md)。本页所述代码与534项测试均指冻结版本，不代表后续工作区。

当前完整批次完成 5/16 轮，安全通过 3 轮。验收口径：到达终点，所有圆柱与墙体模型净距均 ≥0.02m。

## 修正范围

沿用方案A（消除首步不可行死区）与B（近终点制动、静止转正、低速接近候选），保留按预测剩余有效期裁剪求解预算。B只参与完整目标函数与安全检查后的初值竞争。没有实施方案C，没有改任务书目标函数、预测/SRM公式、两份主配置、前进约束或全量静态解析消元+KS。

首批A+B四场景16轮有15轮安全通过，但加噪dual第一障碍净距为−0.093m，见[首批失败档案](../55_escape_terminal_seeds_20261129/README.md)。回放发现：尚有余量的状态也一律从hard_gap=0.02m恢复，允许多次近距离沿障碍前方移动；感知半径从约0.209m跳到0.333m后，下一帧首步间隙已为负，只能被硬门槛拒收。这些输入均来自感知日志，障碍真值只用于事后评估。

本次只修订A的恢复包络起点：令g1为不可改变的首步平均表面间隙，c为按当前车速与CV障碍速度计算的非负径向接近速度，h为前5步时长（默认0.5s），则

```text
escape = hard_gap <= g1 < nominal_gap
reserve0 = max(hard_gap, min(d_min, g1 - h * c))
前5步 floor = reserve0；之后线性恢复至 nominal_gap，恢复目标仍为4s。
```

扣除接近量是为了允许原有“横向障碍接近、静止车加速逃离”的短暂间隙下降。直接固定首步间隙会使两项原有合法逃逸回归失败，已弃用（`pytest_targeted.log`）；修订后这两项与新增余量/接近量测试全部通过。hard_gap、全量静态连续检查及escape_better_than_braking仍强制保留。

**MPC预测时域仍为2s/N=20**。4s是每次重规划中的储备恢复包络目标，不是跨周期倒计时，不能据此保证实际闭环4s内恢复；g1≥nominal_gap时，立即恢复全时域完整名义余量。

## 同口径比较

正常各场景3轮，扰动各1轮；噪声0.01m、延迟0.05s、场景速度上限0.28m/s。使用相同运行器和评估器、相同扰动种子序列。ROS调度不同，不是逐帧严格配对试验。

| 版本 | 批次 | 场景 | 安全通过 | 最小圆柱距/m | 最小墙距/m | 到达/s | 最大P95/ms | 最低接受率 |
|---|---|---|---:|---:|---:|---:|---:|---:|
| 54基线 | nominal | crossing | 3/3 | 0.424 | 1.334 | 22.22–24.58 | 74.2 | 99.2% |
| 54基线 | nominal | dual | 3/3 | 0.389 | 0.826 | 47.29–69.53 | 79.7 | 100.0% |
| 54基线 | nominal | mixed | 3/3 | 0.405 | 1.252 | 22.95–25.20 | 64.3 | 100.0% |
| 54基线 | nominal | occlusion | 3/3 | 1.686 | 1.682 | 19.61–19.95 | 44.6 | 100.0% |
| 54基线 | impaired | crossing | 1/1 | 0.455 | 1.454 | 22.33–22.33 | 58.2 | 100.0% |
| 54基线 | impaired | dual | 1/1 | 0.214 | 0.508 | 47.41–47.41 | 90.2 | 93.3% |
| 54基线 | impaired | mixed | 1/1 | 0.325 | 1.000 | 29.94–29.94 | 87.6 | 100.0% |
| 54基线 | impaired | occlusion | 1/1 | 1.767 | 1.695 | 19.57–19.57 | 42.6 | 100.0% |
| 55首批A+B | nominal | crossing | 3/3 | 0.437 | 1.070 | 22.13–25.26 | 56.3 | 100.0% |
| 55首批A+B | nominal | dual | 3/3 | 0.376 | 0.517 | 46.24–47.40 | 79.3 | 99.8% |
| 55首批A+B | nominal | mixed | 3/3 | 0.296 | 1.000 | 25.26–28.22 | 77.6 | 100.0% |
| 55首批A+B | nominal | occlusion | 3/3 | 1.690 | 1.689 | 19.24–19.78 | 42.8 | 100.0% |
| 55首批A+B | impaired | crossing | 1/1 | 0.372 | 1.084 | 27.93–27.93 | 57.4 | 100.0% |
| 55首批A+B | impaired | dual | 0/1 | -0.093 | 1.150 | 47.10–47.10 | 85.2 | 89.6% |
| 55首批A+B | impaired | mixed | 1/1 | 0.458 | 0.899 | 30.80–30.80 | 74.9 | 100.0% |
| 55首批A+B | impaired | occlusion | 1/1 | 1.773 | 1.700 | 20.53–20.53 | 37.6 | 100.0% |
| 56修订 | nominal | crossing | 1/1 | 0.541 | 1.362 | 25.84–25.84 | 77.1 | 100.0% |
| 56修订 | impaired | crossing | 1/1 | 0.177 | 0.848 | 31.35–31.35 | 78.2 | 99.4% |
| 56修订 | impaired | dual | 0/1 | -0.048 | 1.256 | 34.43–34.43 | 81.8 | 83.4% |
| 56修订 | impaired | mixed | 0/1 | -0.091 | 1.104 | 34.77–34.77 | 87.0 | 83.7% |
| 56修订 | impaired | occlusion | 1/1 | 1.682 | 1.680 | 20.12–20.12 | 44.4 | 100.0% |

## dual终点阶段、接管与拒收

终点阶段从首次进入0.6m范围起到到达，可能包括动态避障等待、离开范围后的返回；近终点停滞仅累计0.1m<距离<0.6m且|v|<0.05m/s的请求间隔（每段封顶0.25s）。B选择次数表示使用该初值，不能证明所有后续执行动作仍遵循整段初值。

| 版本/批次/轮次 | 到达/s | 终点阶段/s | 低速停滞/s | B选择 | 求解结果类型计数 | 拒收 |
|---|---:|---:|---:|---:|---|---|
| 54/nominal/dual_01 | 47.29 | 20.60 | 5.20 | 0 | {'converged': 459, 'budget_candidate': 9, 'escape_candidate': 5} | 无 |
| 54/nominal/dual_02 | 69.53 | 34.44 | 7.10 | 0 | {'converged': 676, 'escape_candidate': 3, 'budget_candidate': 15} | 无 |
| 54/nominal/dual_03 | 48.83 | 6.43 | 1.27 | 0 | {'converged': 467, 'escape_candidate': 1, 'budget_candidate': 14} | 无 |
| 54/impaired/dual_01 | 47.41 | 6.01 | 1.90 | 0 | {'converged': 376, 'budget_candidate': 43, 'escape_candidate': 15, 'static_solve_budget': 21, 'solver_failure': 7} | {'result rejected: prediction_expired': 3, 'solver failure': 28} |
| 55/nominal/dual_01 | 46.72 | 12.14 | 0.51 | 0 | {'converged': 444, 'budget_candidate': 20} | 无 |
| 55/nominal/dual_02 | 46.24 | 12.51 | 0.71 | 0 | {'budget_candidate': 16, 'converged': 446} | 无 |
| 55/nominal/dual_03 | 47.40 | 12.65 | 0.81 | 6 | {'converged': 411, 'budget_candidate': 60, 'escape_candidate': 3, 'static_solve_budget': 1} | {'solver failure': 1} |
| 55/impaired/dual_01 | 47.10 | 14.28 | 1.45 | 6 | {'budget_candidate': 67, 'converged': 337, 'escape_candidate': 9, 'solver_failure': 12, 'static_solve_budget': 11, 'dynamic_solve_budget': 25} | {'solver failure': 48} |
| 56/impaired/dual_01 | 34.43 | 2.23 | 0.00 | 0 | {'converged': 238, 'budget_candidate': 56, 'solver_failure': 26, 'static_solve_budget': 3, 'escape_candidate': 3, 'dynamic_solve_budget': 30} | {'solver failure': 59} |
| 56先导/pilot/dual_01 | 49.29 | 16.40 | 1.90 | 8 | {'budget_candidate': 29, 'converged': 452, 'escape_candidate': 9} | 无 |

## 接受范围与证据

- `pytest.log`：534项完整回归通过；目标函数、动态硬底线、原有逃逸、近终点初值与时效保护均有覆盖。
- `before/after`与对应SHA256保存这次包络修订前后源码；`protected_sources.json`中的21份任务公式/配置文件未动。`source_audit.json`保存最终批次与当前源码的核对结果。
- 每轮保留原始感知、里程计、事后评估用真值、controller日志、源文件SHA256、trial配置与summary。先导试验与完整重复批次分列，不能以先导安全到达替代完整批次。
- 安全通过不代表每次SLSQP收敛，budget_candidate/escape_candidate和拒收均单列。B和A的效果没有做独立消融，不把整批变化归因于B；第二障碍前与终点附近绕行仍需看轨迹，本轮没有改目标函数或增加方案C来保证消除局部极小。
- 重建：本目录`summarize.py`、`plot_results.py`；源码完整性：`audit.py --require-complete`。
- 复现：先source ROS Humble、perception_ws、runtime_ros，再运行本目录 `reproduce.py --output /tmp/sa_ab_refined_reproduction`，使用全新输出目录。

本批为有限仿真样本，净距基于圆形车体、估计尺寸与采样轨迹插值，不能推导任意环境全局最优或物理安全保证。
