# 方案 A+B：逃逸可行性、近终点初值与时效验证（2026-11-29）

**首批失败归档，非当前验收版本。** 本目录16轮中15轮安全通过；加噪dual第一障碍出现负间隙。继续修订见 [56恢复包络试验](../56_escape_reserve_refinement_20261129/README.md)。本页“after/本轮”均指本目录冻结版本，不代表后续工作区代码。

最终批次当前完成 16 轮，安全到达 15 轮。门槛：到达，所有圆柱与墙体模型净距均 ≥0.02 m。

## 已实现

A：触发区间改为 `hard_gap <= dyn_gap1 < nominal_gap`，消除显式 Euler 首步锁定造成的原阈值死区。保留硬间隙、动态机会约束、完整静态检查和 `escape_better_than_braking`。

B：近终点（<0.6 m）航向偏差 >0.45 rad，或原初值不能在容差圈内停车时，评估“制动至静止—原地转正—低速接近并停车”候选。只在完整安全检查通过且全目标代价更低，或原初值低速无进展时切入 SLSQP；目标函数未改。日志 `terminal seed;` 标记选择。方案 C 未实施。

## 验证中修正的明确问题

1. 原 results/54 加噪 dual 的 28 次求解失败中，27 次落在旧首步不可行区间；见 `deadzone_audit.json`。
2. 不能把恢复完整 nominal_gap 强行限定在 1.2 s 或 2 s 内。回放估计轨迹 plan 370：即使忽略朝向约束、按最大速度估计可达距离，2 s 末的表面间隙上界仍低于 nominal_gap。这会再次制造数学不可行，尽管存在保持硬间隙、优于制动的逃逸。新增固定感知输入回归覆盖此例。
3. 当前恢复包络目标为 4 s：前 5 步保持 hard_gap，随后单调恢复至 nominal_gap。**MPC 预测时域仍为 2 s、N=20**，因此一次预测不强制已达到完整名义储备；未触发逃逸的障碍仍全时域保留完整名义储备。该恢复时间是运行安全包络参数，不是延长预测时域。每次重规划重新计算包络，它不是跨周期倒计时，不能据此宣称闭环必在4s内恢复完整储备；一旦首步间隙恢复至 nominal_gap，就立即恢复全时域完整名义储备。
4. 无静态圆时，旧求解预算可达到约135 ms，但控制器仍要求方案接收时预测至少有效100 ms。已在提交时按 `min(原预算,85ms,预测截止-当前ROS时间-100ms-20ms转交余量)` 裁剪；不足5ms时等新观测，worker 再扣除排队时间，求解器在线上限统一为85ms。独立的过期与租约门槛保持不变，没有执行已过期方案。

## 保留的探索试验

| 目录 | 安全通过 | r3_b间隙/m | 接受率 | P95/ms |
|---|---:|---:|---:|---:|
| pilot | True | 0.236 | 84.8% | 88.6 |
| pilot_horizon_recovery | False | -0.055 | 89.8% | 136.8 |
| pilot_deadline_budget | False | -0.094 | 87.6% | 82.5 |
| pilot_feasible_recovery | True | 0.406 | 100.0% | 78.5 |

前两组分别在1.2s和2s末强制恢复完整名义余量；第三组只修正时效预算，仍有负间隙。第四组同时采用可达的恢复包络与时效预算。它们不是最终重复批次，未隐藏失败。

## 四场景同口径对照

正常每场景3轮，加噪延迟每场景1轮。噪声0.01m、扫描延迟0.05s。场景速度上限仍为0.28m/s。与 results/54 使用相同运行器、评估器与场景设置；ROS调度使重复试验不是逐帧严格配对。真值仅用于录制后的独立评估。到达耗时从首个请求计时；终点阶段从首次进入0.6m起到到达，包括可能离开该范围或动态避障等待，不能一概解释为无效耗时。

| 版本 | 批次 | 场景 | 安全通过 | 最小圆柱间隙/m | 最小墙距/m | 到达用时/s | 最大P95/ms | 最低接受率 |
|---|---|---|---:|---:|---:|---:|---:|---:|
| before | nominal | crossing | 3/3 | 0.424 | 1.334 | 22.22–24.58 | 74.2 | 99.2% |
| before | nominal | dual | 3/3 | 0.389 | 0.826 | 47.29–69.53 | 79.7 | 100.0% |
| before | nominal | mixed | 3/3 | 0.405 | 1.252 | 22.95–25.20 | 64.3 | 100.0% |
| before | nominal | occlusion | 3/3 | 1.686 | 1.682 | 19.61–19.95 | 44.6 | 100.0% |
| before | impaired | crossing | 1/1 | 0.455 | 1.454 | 22.33–22.33 | 58.2 | 100.0% |
| before | impaired | dual | 1/1 | 0.214 | 0.508 | 47.41–47.41 | 90.2 | 93.3% |
| before | impaired | mixed | 1/1 | 0.325 | 1.000 | 29.94–29.94 | 87.6 | 100.0% |
| before | impaired | occlusion | 1/1 | 1.767 | 1.695 | 19.57–19.57 | 42.6 | 100.0% |
| after | nominal | crossing | 3/3 | 0.437 | 1.070 | 22.13–25.26 | 56.3 | 100.0% |
| after | nominal | dual | 3/3 | 0.376 | 0.517 | 46.24–47.40 | 79.3 | 99.8% |
| after | nominal | mixed | 3/3 | 0.296 | 1.000 | 25.26–28.22 | 77.6 | 100.0% |
| after | nominal | occlusion | 3/3 | 1.690 | 1.689 | 19.24–19.78 | 42.8 | 100.0% |
| after | impaired | crossing | 1/1 | 0.372 | 1.084 | 27.93–27.93 | 57.4 | 100.0% |
| after | impaired | dual | 0/1 | -0.093 | 1.150 | 47.10–47.10 | 85.2 | 89.6% |
| after | impaired | mixed | 1/1 | 0.458 | 0.899 | 30.80–30.80 | 74.9 | 100.0% |
| after | impaired | occlusion | 1/1 | 1.773 | 1.700 | 20.53–20.53 | 37.6 | 100.0% |

## dual 终点阶段与接管明细

| 版本/批次/轮次 | 到达/s | 终点阶段/s | 近终点低速停滞/s | B种子选择 | 回退计数 | 拒收 |
|---|---:|---:|---:|---:|---|---|
| before/nominal/dual_01 | 47.29 | 20.60 | 5.20 | 0 | {'converged': 459, 'budget_candidate': 9, 'escape_candidate': 5} | 无 |
| before/nominal/dual_02 | 69.53 | 34.44 | 7.10 | 0 | {'converged': 676, 'escape_candidate': 3, 'budget_candidate': 15} | 无 |
| before/nominal/dual_03 | 48.83 | 6.43 | 1.27 | 0 | {'converged': 467, 'escape_candidate': 1, 'budget_candidate': 14} | 无 |
| before/impaired/dual_01 | 47.41 | 6.01 | 1.90 | 0 | {'converged': 376, 'budget_candidate': 43, 'escape_candidate': 15, 'static_solve_budget': 21, 'solver_failure': 7} | {'result rejected: prediction_expired': 3, 'solver failure': 28} |
| after/nominal/dual_01 | 46.72 | 12.14 | 0.51 | 0 | {'converged': 444, 'budget_candidate': 20} | 无 |
| after/nominal/dual_02 | 46.24 | 12.51 | 0.71 | 0 | {'budget_candidate': 16, 'converged': 446} | 无 |
| after/nominal/dual_03 | 47.40 | 12.65 | 0.81 | 6 | {'converged': 411, 'budget_candidate': 60, 'escape_candidate': 3, 'static_solve_budget': 1} | {'solver failure': 1} |
| after/impaired/dual_01 | 47.10 | 14.28 | 1.45 | 6 | {'budget_candidate': 67, 'converged': 337, 'escape_candidate': 9, 'solver_failure': 12, 'static_solve_budget': 11, 'dynamic_solve_budget': 25} | {'solver failure': 48} |

## 结果解释与剩余问题

正常 dual 到达耗时：基线 47.29–69.53s，本轮 46.24–47.40s。近终点低速停滞从基线 1.27–7.10s，变为本轮 0.51–0.81s。

B 是有条件的初值竞争，不保证控制器始终采取其“制动—转正—接近”动作。例如正常 dual_01/02 没有选中 B，dual_03 选中次数见上表；不能把整批改善都归因于 B。**终点附近与第二障碍前的绕行仍未完全消除**；当前 2s 局部代价可能仍偏好运动绕行。本轮没有改目标函数或实施方案C，不能宣称已根治所有局部极小。

加噪 dual：接受率 93.3% → 89.6%，r3_b最小间隙 0.214 → 0.443m，到达用时 47.41 → 47.10s；拒收由 {'result rejected: prediction_expired': 3, 'solver failure': 28} 变为 {'solver failure': 48}。

全部最终试验的接管/拒收计数（保留预算候选与失败，安全通过不代表每轮求解都收敛）：

| 批次 | 求解结果类型计数 | 控制器拒收计数 |
|---|---|---|
| nominal | {'converged': 3337, 'budget_candidate': 129, 'escape_candidate': 12, 'static_solve_budget': 1} | {'solver failure': 1} |
| impaired | {'converged': 1104, 'escape_candidate': 18, 'budget_candidate': 84, 'solver_failure': 12, 'static_solve_budget': 11, 'dynamic_solve_budget': 25} | {'solver failure': 48} |

![同口径对照](validation_overview.png)

## 回归与证据

- `pytest.log`：532项通过，含首步死区边界、硬间隙拒绝、完整储备恢复目标、物理不可达状态、近终点初值与闭环、完整静态检查、剩余有效期与排队预算。
- `before/`、`after/` 保存关键源码及 SHA256；两份主配置与 Stage1、预测、风险模块保持不变。沿用全量静态解析消元+KS，保持前进约束；没有添加全局规划或方案C。
- 原始 recording.jsonl、controller.jsonl、summary.json、trial.json、source_sha256.json 均按轮保存。安全到达不能等同于 SLSQP 每轮收敛；预算候选与逃逸接管另列。
- `source_audit.json` 记录本批冻结时，各轮源文件与当时工作区、after快照及21份保护文件一致。后续56已修改工作区，重新运行本目录audit.py会正确报告版本差异；当前版本核对见56报告。
- `暂停记录.md` 是中途关机时的历史状态；本文件与最新试验反映恢复后的进展。
- 重建报告与图：运行本目录 `summarize.py` 和 `plot_results.py`。仿真复现：先加载 ROS Humble、`perception_ws` 与 `runtime_ros` 的 setup.bash，再运行 `python3 results/55_escape_terminal_seeds_20261129/reproduce.py --output /tmp/sa_ab_reproduction`（使用新目录）。脚本自动选择空闲域/端口，正常3轮、扰动1轮。

本批次是有限仿真验证，净距基于圆形车体、估计尺寸和采样轨迹插值；不存在任意场景的全局最优或安全证明。
