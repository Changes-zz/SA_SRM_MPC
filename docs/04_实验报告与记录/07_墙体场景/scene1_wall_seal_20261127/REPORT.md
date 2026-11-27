# scene1 墙体动态收敛与封板复测（2026-11-27）

[原始数据](../../../../results/46_wall_confirmation_20261127/) · [预设验收口径](../../../../results/46_wall_confirmation_20261127/CRITERIA.md) · [发布判定](../../../../results/46_wall_confirmation_20261127/release.json) · [冻结源码](../../../../results/46_wall_confirmation_20261127/snapshot_final/)

**本轮按修订硬门槛完成仿真封板。**

封板范围为 scene1 指定走廊、正常 L 墙轨迹、0.4 m/s 请求上限，四场景各 3 轮无噪声及各 1 轮 0.01 m 测距噪声/50 ms 延迟。真实硬件无驱动 dry-run 仍待实际输入与标定验证。

| 组别 | 完成/计划 | 到达 | 最小净距估计 m | 单轮 P95 最大 ms | NEES95 覆盖最低 | 容量遗漏 |
|---|---:|---:|---:|---:|---:|---:|
| final | 12/12 | 12/12 | 0.097 | 108.8 | 100.0% | 0 |
| impaired | 4/4 | 4/4 | 0.163 | 105.0 | 100.0% | 0 |

## 实现与验收口径

1. `integration/solver.py` 逐字节恢复 results/43 的 final_control 快照，恢复全时域 dynamic_upper。没有重新调整 ftol、85 ms 内部截断、外部预算、代数消元或独立守卫。还原哈希见 solver_restoration.json。
2. 新生轨迹首帧为 tentative、hits=1，不进入输出的动态障碍集合。下一次输入命中同一轨迹后 hits=2、转为 active；确认前缺测或观测过期即销毁，不进入 coasting/lost。暂存候选使完整可见性为 false；计数和删除 ID 保留在 scene。
3. 已确认 lost 的唯一同 UID 后验恢复，或原有双方唯一空间核销支持的新 UID 回归，可直接 active；新 UID 核销不复制旧速度。歧义匹配仍保留丢失假设，不把邻近新目标强行恢复。
4. 按本轮要求，采纳率仅作诊断。硬门槛为 16/16 到达、所有目标及墙净距估计 ≥0.02 m、各轮 P95 <150 ms、匹配 NEES95 覆盖 ≥90%、真实重现捕获与速度上限恢复 ≤1 s、静/动态容量遗漏为 0。误检、拆圆、漏检独立披露。

## 五点与四点对照

每组使用相同两帧确认代码，先独立运行固定视角反复 L 墙遮挡 50 s，再运行 0.01 m 噪声 mixed shadow 28 s。两组误检与拆圆计数相同。五点捕获最大 0.7 s，但 tentative 随后的二次降速使上限最晚 1.248 s 才恢复；四点捕获最大 0.4 s、实际恢复最大 0.948 s，最终选四点。原先仅看重现前上限会漏掉二次下降，已修正审计；五点的 12 轮无噪声及 1 轮轻扰动完整保留在 exploration/min5_recovery_failure，不计入最终四点 16 轮。

| 最少点数 | 场景 | 近似可见样本 | 原始单圆 | 未匹配动态 | 静柱 active 归动态 | 拆圆 | 重现最大捕获 s | 最大恢复 s |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| 5 | [restored_occlusion_shadow](../../../../results/46_wall_confirmation_20261127/comparison/min5/restored_occlusion_shadow/) | 280 | 187 | 0 | 0 | 0 | 0.700 | 1.248 |
| 5 | [noisy_shadow](../../../../results/46_wall_confirmation_20261127/comparison/min5/noisy_shadow/) | 448 | 448 | 0 | 0 | 0 | — | — |
| 4 | [restored_occlusion_shadow](../../../../results/46_wall_confirmation_20261127/comparison/min4/restored_occlusion_shadow/) | 284 | 212 | 0 | 0 | 0 | 0.400 | 0.948 |
| 4 | [noisy_shadow](../../../../results/46_wall_confirmation_20261127/comparison/min4/noisy_shadow/) | 446 | 446 | 0 | 0 | 0 | — | — |

正式配置：min_circle_fit_points=4，min_circle_fit_curvature=0.010 m，max_circle_fit_residual=0.025 m；保留 circles_from_visibles=true、真实点拟合、墙背侧过滤和半径筛选。选择记录见 [selection.json](../../../../results/46_wall_confirmation_20261127/selection.json)。

## 选定配置的真实重复遮挡

| 事件 | 中心视线重现时间 s | active 捕获延迟 s | 上限恢复延迟 s | 控制请求消费延迟 s | 上限在重现前已恢复 |
|---|---:|---:|---:|---:|---|
| 初次出现 | 3.472 | 0.200 | 0.708 | 0.238 | True |
| 重现 | 11.772 | 0.300 | 0.848 | 0.338 | True |
| 重现 | 20.172 | 0.200 | 0.738 | 0.228 | True |
| 重现 | 28.572 | 0.400 | 0.948 | 0.438 | True |
| 重现 | 36.972 | 0.400 | 0.938 | 0.428 | True |
| 重现 | 45.372 | 0.400 | 0.938 | 0.428 | True |

active 捕获按源采集时间戳核对，另列控制器首次消费对应 active 轨迹的 ROS 时间延迟，包含传输与调度。核对重现后第 1 秒内的所有下降，上限若二次下降则取其后恢复时刻；重现前已恢复不能掩盖新下降。未发生新下降且起点已恢复时记 0，active 捕获始终单列。运动组若没有经过重复遮挡，由上表至少两次真实重复重现补足证据。匹配 active 的首次出生和真实重现分别记录于机器评估。

## 16 轮独立复测

| 轮次 | 到达 | 动态净距最低 m | 墙净距 m | P95 ms | NEES95 | 容量遗漏 | 硬失败项 |
|---|---|---:|---:|---:|---:|---:|---|
| [final/crossing_01](../../../../results/46_wall_confirmation_20261127/final/crossing_01/) | 是 | 0.097 | 1.121 | 102.7 | 100.0% | 0 | 无 |
| [final/crossing_02](../../../../results/46_wall_confirmation_20261127/final/crossing_02/) | 是 | 0.230 | 0.537 | 106.3 | 100.0% | 0 | 无 |
| [final/crossing_03](../../../../results/46_wall_confirmation_20261127/final/crossing_03/) | 是 | 0.275 | 0.546 | 106.7 | 100.0% | 0 | 无 |
| [final/dual_01](../../../../results/46_wall_confirmation_20261127/final/dual_01/) | 是 | 0.357 | 1.246 | 91.5 | 100.0% | 0 | 无 |
| [final/dual_02](../../../../results/46_wall_confirmation_20261127/final/dual_02/) | 是 | 0.350 | 1.129 | 93.8 | 100.0% | 0 | 无 |
| [final/dual_03](../../../../results/46_wall_confirmation_20261127/final/dual_03/) | 是 | 0.210 | 0.539 | 108.0 | 100.0% | 0 | 无 |
| [final/mixed_01](../../../../results/46_wall_confirmation_20261127/final/mixed_01/) | 是 | 0.157 | 0.520 | 108.8 | 100.0% | 0 | 无 |
| [final/mixed_02](../../../../results/46_wall_confirmation_20261127/final/mixed_02/) | 是 | 0.152 | 0.537 | 107.3 | 100.0% | 0 | 无 |
| [final/mixed_03](../../../../results/46_wall_confirmation_20261127/final/mixed_03/) | 是 | 0.216 | 0.538 | 104.5 | 100.0% | 0 | 无 |
| [final/occlusion_01](../../../../results/46_wall_confirmation_20261127/final/occlusion_01/) | 是 | 1.581 | 1.699 | 42.7 | 100.0% | 0 | 无 |
| [final/occlusion_02](../../../../results/46_wall_confirmation_20261127/final/occlusion_02/) | 是 | 1.576 | 1.700 | 45.9 | 100.0% | 0 | 无 |
| [final/occlusion_03](../../../../results/46_wall_confirmation_20261127/final/occlusion_03/) | 是 | 1.581 | 1.700 | 53.2 | 100.0% | 0 | 无 |
| [impaired/crossing_01](../../../../results/46_wall_confirmation_20261127/impaired/crossing_01/) | 是 | 0.278 | 0.545 | 104.1 | 100.0% | 0 | 无 |
| [impaired/dual_01](../../../../results/46_wall_confirmation_20261127/impaired/dual_01/) | 是 | 0.384 | 1.318 | 93.1 | 100.0% | 0 | 无 |
| [impaired/mixed_01](../../../../results/46_wall_confirmation_20261127/impaired/mixed_01/) | 是 | 0.163 | 0.529 | 105.0 | 100.0% | 0 | 无 |
| [impaired/occlusion_01](../../../../results/46_wall_confirmation_20261127/impaired/occlusion_01/) | 是 | 1.557 | 1.694 | 43.9 | 100.0% | 0 | 无 |

![逐轮硬指标与采纳诊断](../../../../results/46_wall_confirmation_20261127/figures/trials.png)

## 采纳率诊断：停车等待期与运动期

按完成求解所对应 request.state[3] 的绝对速度分桶：|v|<0.05 m/s 为低速/停车等待，|v|≥0.05 m/s 为运动。低速桶也包含起步和终点减速，不把它们自动解释为障碍等待；未能关联 request 的结果单列。表中是结果事件数，不是持续时间。

| 轮次 | 总采纳率 | 停车 接受/总数 | 停车采纳率 | 运动 接受/总数 | 运动采纳率 | 拒收中停车占比 | 未关联数 |
|---|---:|---:|---:|---:|---:|---:|---:|
| final/crossing_01 | 64.9% | 33/133 | 24.8% | 154/155 | 99.4% | 99.0% | 0 |
| final/crossing_02 | 74.3% | 42/114 | 36.8% | 169/170 | 99.4% | 98.6% | 0 |
| final/crossing_03 | 82.9% | 74/122 | 60.7% | 169/171 | 98.8% | 96.0% | 0 |
| final/dual_01 | 99.1% | 63/66 | 95.5% | 257/257 | 100.0% | 100.0% | 0 |
| final/dual_02 | 99.4% | 70/72 | 97.2% | 249/249 | 100.0% | 100.0% | 0 |
| final/dual_03 | 75.5% | 52/130 | 40.0% | 189/189 | 100.0% | 100.0% | 0 |
| final/mixed_01 | 71.8% | 78/173 | 45.1% | 164/164 | 100.0% | 100.0% | 0 |
| final/mixed_02 | 72.9% | 64/155 | 41.3% | 184/185 | 99.5% | 98.9% | 0 |
| final/mixed_03 | 72.4% | 42/122 | 34.4% | 168/168 | 100.0% | 100.0% | 0 |
| final/occlusion_01 | 100.0% | 4/4 | 100.0% | 135/135 | 100.0% | — | 0 |
| final/occlusion_02 | 100.0% | 3/3 | 100.0% | 135/135 | 100.0% | — | 0 |
| final/occlusion_03 | 100.0% | 3/3 | 100.0% | 135/135 | 100.0% | — | 0 |
| impaired/crossing_01 | 75.7% | 57/127 | 44.9% | 173/177 | 97.7% | 94.6% | 0 |
| impaired/dual_01 | 96.3% | 55/67 | 82.1% | 256/256 | 100.0% | 100.0% | 0 |
| impaired/mixed_01 | 71.6% | 65/163 | 39.9% | 192/196 | 98.0% | 96.1% | 0 |
| impaired/occlusion_01 | 100.0% | 6/6 | 100.0% | 143/143 | 100.0% | — | 0 |

合并 16 轮：749/762 次拒收（98.3%）发生在低速桶；运动期加权采纳率为 2872/2885（99.55%）。

每桶的监督层拒收与 solver fallback 计数均保存在 assessment.json。没有通过修改 ftol、预算或移除安全拒收来提高该诊断项。

## 两帧确认效果与感知残留

| 组别 | 确认前被删除的候选 ID 数 | 未匹配动态样本 | 其中近墙 | 原始拆圆样本 | 静柱 active 归动态样本 |
|---|---:|---:|---:|---:|---:|
| final | 10 | 50 | 14 | 3 | 0 |
| impaired | 8 | 55 | 42 | 1 | 1 |

确认前删除包含真实目标仅出现一帧的边缘返回，不能全部称为噪点。未匹配/拆圆按目标-帧计数，近墙不自动等于墙体身份真值。详见各轮 classification_matches、perception_counts 和记录；NEES 只涵盖 0.6 m 门控匹配样本，漏检另列。

## 版本、回归与真机准备

正式 16 轮控制源码、配置和实际提取器库一致；选中 shadow 与正式版本一致：True。105 个冻结文件与仿真控制资源核对，真实配置仅在全部门槛通过后同步。回归结果：{'tests': 468, 'failures': 0, 'errors': 0, 'skipped': 0}；另有 3 条既有 SciPy bounds clipping 警告。

五份提取器补丁和已有首步/连续几何守卫保留；运行入口见[墙体动态指南](../../../06_场景验证/墙体与动态验证.md)。每轮结束后才评估，性能实验未与全量回归并行。

已同步 lidar_real.yaml 的 extractor、bridge 和 tracker 算法块，保留实际输入映射 /scan、/odom 与 child 速度坐标系；测量标准差模板统一为 0.1 m 初值，尚须实测标定。未更改激光外参、范围或帧模板。同步记录见 [real_sync.json](../../../../results/46_wall_confirmation_20261127/real_sync.json)。

真实硬件输入、TF、里程计速度坐标、时钟与噪声标定按[真机无驱动准备](../../../06_场景验证/真机无驱动准备.md)核对。当前没有实际硬件 dry-run 证据。正常 L 墙峰值速度 0.45 m/s、峰值加速度 0.3375 m/s²，基础 CV q=0.4；本次不覆盖高机动折返压力工况。

净距是 0.3 m 机器人圆、0.2 m 目标圆及地图占用盒的采样分段线性估计，未包含接触传感器、定位不确定性或采样间加速度界。限速生命周期退出不表示墙后已证明无人。

[完整评估](../../../../results/46_wall_confirmation_20261127/assessment.json) · [回归日志](../../../../results/46_wall_confirmation_20261127/tests.log) · [还原证明](../../../../results/46_wall_confirmation_20261127/solver_restoration.json) · [封板检查](../../../../results/46_wall_confirmation_20261127/release.json)
