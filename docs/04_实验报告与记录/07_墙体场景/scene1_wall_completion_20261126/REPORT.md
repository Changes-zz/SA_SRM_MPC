# scene1 求解与遮挡恢复修复复测（2026-11-26—27）

结论：**本轮仍有门槛未通过，不作墙体动态正式封板。**

当前保留跟踪与正常 L 墙修改，求解/提交调参已回退；回退后 455 项回归通过。固定视角反复遮挡仍出现 1.9 s 捕获延迟，尚未满足完整重现要求。

统一求解调参候选版 12/12 到达，动态/墙体最小净距估计 -0.093/0.581 m，单轮采纳率最低 66.9%，各轮 worker elapsed P95 最大 140.2 ms。
轻度扰动 3/4 到达，动态/墙体最小净距估计 -0.087/0.321 m，单轮采纳率最低 86.9%，P95 最大 120.7 ms。

数据：[results/44](../../../../results/44_wall_dynamic_completion_20261126)；[运行前口径](../../../../results/44_wall_dynamic_completion_20261126/CRITERIA.md)；[逐项门槛与核销审计](../../../../results/44_wall_dynamic_completion_20261126/assessment.json)；此前基线：[results/43 assessed](../../../../results/43_wall_dynamic_fix_20261126/assessed)。

## 实现与回退

候选实现：[solver.py 快照](../../../../results/44_wall_dynamic_completion_20261126/snapshots/candidate/integration/solver.py)；当前保留：[lidar_tracks.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/lidar_tracks.py)。
求解调参候选未通过闭环验收，已回退 solver、integration_config 和提交预留改动到 results/43 的冻结版本。下面第 1–4 项是已尝试并留存于快照的候选实现，**不是当前启用的运行基线**；第 5–6 项跟踪与正常 L 墙修改保留。

1. `best` 捕获仅在初值自身可行时受初值目标值约束；初值不满足约束时，允许记录目标较高的可行点。超时入选仍完整通过输入、松弛上界、首步净距、连续墙体、无恶化脱困和父进程有效期检查。
2. 取消 0.085 s 雷达隐藏截断，配置静态总求解预算 0.11 s，并与调用方在线预算取较小值（外部 0.15 s，worker 传入 90%）。目标收敛先用 3e-4；成功但残差过大时，在同一截止时间内精修到 1e-6，不扩大 1e-4 修复上限或 1e-6 独立验证容差。
3. 对低采纳率进行了额外探测：直接收紧 ftol、同预算精修、代数消元与可达路程余量均有完整记录。消元/余量探索未稳定改善采纳率，已从生产代码撤回；对应源码与导数验证保存在 snapshots。最终保留原始完整松弛变量、整个预测时域 0.1 m 名义净距及三步相对位移余量，没有用降低安全要求换采纳率。
4. 调度端为最近实际求解耗时预留有效预测窗口，取消最多只预留 50 ms 的限制；不会扩大预测有效期。
5. 丢失重现采用随丢失时间扩展的空间门控（0.35 m + 0.5 m/s × 丢失记录年龄），仅双方唯一的新生轨迹/相同 UID 可核销对应丢失记录，不污染新后验速度；旧 UID 仍出现或多个目标竞争时保留记录。`max_lost_age=2.5 s` 从最后观测计算；退出与重现核销分别记录。
6. 选定正常拐角遮挡：L 墙空间路径不变，余弦峰值速度从 0.6 降为 0.45 m/s，理论峰值加速度从 0.60 降为 0.3375 m/s²；基础 CV 过程噪声标准差 0.4 m/s² 不变。本轮未引入 NIS 自适应 Q，也不把较低加速度结果外推到此前高机动轨迹。

## 求解调参候选的独立诊断复测

| 轮次 | 到达 | 动态净距 m | 墙净距 m | 采纳率 | P95 ms | 匹配 NEES95 覆盖 | 门槛 |
|---|---|---:|---:|---:|---:|---:|---|
| crossing_01 | 是 | -0.069 | 0.984 | 66.9% | 135.4 | 100.0% | dynamic_clearance, acceptance_below_95 |
| crossing_02 | 是 | 0.153 | 0.898 | 71.2% | 129.0 | 100.0% | acceptance_below_95 |
| crossing_03 | 是 | 0.199 | 0.581 | 78.1% | 126.8 | 100.0% | acceptance_below_95 |
| dual_01 | 是 | 0.543 | 1.687 | 99.1% | 63.6 | 100.0% | 通过 |
| dual_02 | 是 | 0.384 | 1.369 | 99.1% | 78.4 | 100.0% | 通过 |
| dual_03 | 是 | 0.336 | 1.225 | 99.4% | 101.8 | 100.0% | 通过 |
| mixed_01 | 是 | -0.093 | 1.014 | 69.6% | 140.2 | 100.0% | dynamic_clearance, acceptance_below_95, unmatched_dynamic_samples |
| mixed_02 | 是 | -0.0002 | 1.009 | 78.1% | 137.3 | 100.0% | dynamic_clearance, acceptance_below_95, unmatched_dynamic_samples, visible_raw_split |
| mixed_03 | 是 | 0.259 | 1.047 | 85.4% | 129.7 | 100.0% | acceptance_below_95 |
| occlusion_01 | 是 | 1.835 | 1.679 | 97.3% | 49.1 | 100.0% | 通过 |
| occlusion_02 | 是 | 1.766 | 1.671 | 99.4% | 36.3 | 100.0% | 通过 |
| occlusion_03 | 是 | 1.755 | 1.689 | 97.6% | 41.0 | 100.0% | 通过 |

### 分类与遗漏统计

| 组别 | 未匹配动态样本 | 静态/动态容量遗漏 | 运动目标被记为静态 | 静柱 active 被记为动态 |
|---|---:|---:|---:|---:|
| final | 16 | 0/0 | 528 | 96 |
| impaired | 23 | 0/0 | 51 | 517 |

分类计数依赖真值目标身份匹配；运动目标在余弦折返附近可能短暂停留低速，因此“被记为静态”并不全部等于运动时漏判。具体时刻保留在原始数据。未匹配动态为 0 也不等于所有分类均正确。

逐项拒收与超时候选采纳计数：[solver_diagnostics.json](../../../../results/44_wall_dynamic_completion_20261126/solver_diagnostics.json)。本轮不能把剩余拒收全部归因于预算；还存在 SLSQP 局部失败、连续墙体守卫、有效期以及负净距后不可达速度状态。未找到满足闭环验收的可靠修复。

门槛代码：`dynamic_clearance` 为净距底线失败；`acceptance_below_95` 为采纳率不足；`no_reappearance_after_prior_active_track` 表示该移动轮次未形成已跟踪目标的实墙后再次出现，不能证明重现恢复。

## L 墙真实遮挡与恢复

| 轮次 | 最后实墙重现后的 active 延迟 s | 恢复 0.4 上限延迟 s | 重现时已为 0.4 | 生命周期退出数 | 重现核销数 |
|---|---:|---:|---|---:|---:|
| occlusion_01 | 0.400 | 0.000 | 是 | 1 | 1 |
| occlusion_02 | 0.600 | 0.439 | 否 | 1 | 0 |
| occlusion_03 | 0.600 | 0.139 | 否 | 1 | 0 |

延迟以目标中心射线从实体 L 墙后重现为起点；完整圆拟合可晚于部分可见。重现时已经恢复 0.4 上限的延迟记 0，不能解读为重现核销在 0 秒完成。丢失假设可能先因有限寿命退休而解除限速，**不等于墙后区域已由激光证实安全**；保留完整逐次时间线及退休/核销计数。

## 轻度噪声与延迟（诊断，未进入正式验收）

主批次未达标，以下只作为故障范围检查，不代表通过前置条件。四场景各一轮，seed 分别为 4401/4501/4601/4701；在提取器之前对合法有限 range 加 0.01 m 高斯噪声，以仿真时间延迟 0.05 s 后交付。采集时间戳及真值保持，提取器和桥接均消费同一个扰动话题。早期 relay QoS 不兼容的一轮保存在 impaired_qos_failure，并已排除；修正为可靠发布后先完成 170 帧原始提取的 shadow 预检。各轮实际收发、丢弃与交付年龄保存在 assessment.json 的 scan_transport。

| 场景 | 到达 | 动态净距 m | 采纳率 | P95 ms | 未匹配动态 | 拆圆 | 门槛 |
|---|---|---:|---:|---:|---:|---:|---|
| crossing_01 | 是 | 0.450 | 94.6% | 108.6 | 0 | 0 | acceptance_below_95 |
| dual_01 | 是 | 0.311 | 93.0% | 117.3 | 15 | 2 | acceptance_below_95, unmatched_dynamic_samples, visible_raw_split |
| mixed_01 | 否 | -0.087 | 86.9% | 120.7 | 8 | 0 | arrival, dynamic_clearance, acceptance_below_95, unmatched_dynamic_samples |
| occlusion_01 | 是 | 1.675 | 99.1% | 38.3 | 0 | 0 | last_reappearance_cap |

轻扰动单轮好于某些无噪声轮次时，也不能抵消无噪声失败；噪声和时序会改变局部最优路径，不能据此归因于噪声改善安全性。

## 回退后保留组合的 L 墙复验

solver、integration_config、node 的内容已恢复到 results/43 冻结版本；保留重现核销、2.5 s 丢失寿命及正常 L 墙轨迹。下面三轮为回退后额外启动，不能替代四场景完整验收；部分移动轮次只有初次墙后露面，不能据此证明丢失后重现。实际反复遮挡另用固定视角 shadow 验证。

| 轮次 | 到达 | 采纳率 | 动态净距 m | 匹配 NEES95 覆盖 | 最后墙后露面 active / 上限恢复 s | 寿命退出/重现核销 |
|---|---|---:|---:|---:|---|---|
| occlusion_01 | 是 | 97.6% | 1.672 | 100.0% | 0.600 / 0.000 | 0/2 |
| occlusion_02 | 是 | 98.8% | 1.761 | 100.0% | 0.600 / 0.137 | 1/0 |
| occlusion_03 | 是 | 100.0% | 1.763 | 100.0% | 0.500 / 0.000 | 1/1 |

回退记录：[rollback.json](../../../../results/44_wall_dynamic_completion_20261126/rollback.json)。求解调参候选保存在 snapshots/candidate，未启用为运行基线。

### 固定视角反复遮挡 shadow

回退后的正常 L 墙无驱动录制 50 s，观察到 5 次已观测目标在实墙后再现。匹配 NEES95 覆盖 100.0%；寿命退出/重现核销为 2/0。本组**未满足每次 active 捕获不超过 1 s**。

| 真实重现 sim s | active 延迟 s | 上限恢复延迟 s | 重现时上限已为 0.4 |
|---:|---:|---:|---|
| 11.801 | 1.900 | 0.000 | 是 |
| 20.201 | 0.500 | 0.000 | 是 |
| 28.601 | 0.700 | 0.000 | 是 |
| 37.001 | 1.700 | 0.000 | 是 |
| 45.301 | 1.000 | 0.000 | 是 |

两次捕获延迟为 1.9/1.7 s。以 11.801 s 的实墙重现为例，原始圆直到 13.701 s 才输出，active 同时建立；这段延迟发生在圆提取阶段，不能靠放宽 lost 匹配解决。近似可见样本匹配 147/284，只有 48 个样本有单个近邻原始圆，表明部分遮挡下稳定圆提取仍不足（近似可见判据也不等于完整圆弧可观测）。

所有重复露面时上限已先恢复到 0.4；因此 0 s 限速延迟主要反映有限假设寿命/激光清理，不证明目标重现已核销。此固定视角组核销计数为零；移动三轮有 3 次核销，但尚未逐事件复核门控距离与新旧 UID，不能确认超过原 0.35 m 门控的新 UID 分支已经实测触发。该特定条件有单元测试覆盖。不能把本次修改描述成已经解决所有重现与遮挡安全问题。

原始数据与审计：[restored_occlusion_shadow](../../../../results/44_wall_dynamic_completion_20261126/restored_occlusion_shadow)、[occlusion_shadow_assessment.json](../../../../results/44_wall_dynamic_completion_20261126/occlusion_shadow_assessment.json)。

## 失败迭代与剩余问题

- `probe/`：首次小修改，crossing 94.1%、L 墙 98.8%；不计最终重复。
- `ftol_1e4_attempt/`：直接收紧到 1e-4，crossing 首轮 71.4%；第二轮保留，第三轮为中断诊断数据，明确不计完整轮次。
- `refined_probe/`：同预算精修与提交预留修复，crossing 79.2%、mixed 75.3%，到达但未通过采纳率。
- `elimination_replay.log`：在历史已经进入冲突的状态回放，代数消元降低耗时，但许多状态仍不可行；仅是诊断，不是最终实现；不把更快的拒收解当成可执行解。
- `eliminated_probe/`：单独消元虽降低耗时，但采纳率 55%/62%，尚未解决模型无解；`reachable_probe/` 可达路程余量探测仍仅约 78%/67%。两项均撤回，未用于最终 12 轮。

- 未解决：固定视角反复遮挡：两次 active 捕获超过 1 s，部分遮挡圆提取不足
- 未解决：final/crossing_01: dynamic_clearance, acceptance_below_95
- 未解决：final/crossing_02: acceptance_below_95
- 未解决：final/crossing_03: acceptance_below_95
- 未解决：final/mixed_01: dynamic_clearance, acceptance_below_95, unmatched_dynamic_samples
- 未解决：final/mixed_02: dynamic_clearance, acceptance_below_95, unmatched_dynamic_samples, visible_raw_split
- 未解决：final/mixed_03: acceptance_below_95
- 未解决：impaired/crossing_01: acceptance_below_95
- 未解决：impaired/dual_01: acceptance_below_95, unmatched_dynamic_samples, visible_raw_split
- 未解决：impaired/mixed_01: arrival, dynamic_clearance, acceptance_below_95, unmatched_dynamic_samples
- 未解决：impaired/occlusion_01: last_reappearance_cap
- 未解决：restored/occlusion_01: no_reappearance_after_prior_active_track

## 复现、测试与边界

运行脚本：[run_wall_dynamic_suite.py](../../../../sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py)；[配置与命令指南](../../../06_场景验证/墙体与动态验证.md)。被测候选源码/工具快照、哈希和回退后完整回归见 [snapshots/candidate](../../../../results/44_wall_dynamic_completion_20261126/snapshots/candidate)、[validation.json](../../../../results/44_wall_dynamic_completion_20261126/validation.json)。
- 候选版相同控制 code/config/提取器库下四类各三次重新启动；单轮墙钟上限 90 s，L 墙到达后再录制 8 s。性能试验不与回归测试/离线评估并发。真值仅录制与离线审计，不进入控制器。
- 净距采用 0.3 m 机器人圆盘、0.2 m 圆柱和理想墙体栅格，对采样轨迹做分段线性最小距离；不是接触传感器或带定位误差的物理碰撞保证。
- P95 是 worker result.elapsed，含该次 Stage 4 预测对齐/风险/优化，非整个 ROS 控制链端到端延迟。NEES 只对门控匹配样本统计；100% 覆盖也不证明精确 95% 校准。
- 仅四轮轻度扰动，不覆盖更大噪声、100 ms 以上延迟、全局寻路、未知目标或高机动折返。此前负净距压力测试失败仍有效。
- 本轮求解器候选失败后，运行代码已回退，不能把候选数据宣称为当前组合的完整验收。尚无真机传感器与底盘联机证据；本轮没有向未知硬件发送驱动命令。真机 dry-run 首先应禁用驱动，核对 TF、时间戳、话题与丢失生命周期策略，再另行进行限速实车测试。

## 图形复核

![采纳率](../../../../results/44_wall_dynamic_completion_20261126/figures/acceptance.png)

![最差净距轮次](../../../../results/44_wall_dynamic_completion_20261126/figures/worst_clearance.png)
