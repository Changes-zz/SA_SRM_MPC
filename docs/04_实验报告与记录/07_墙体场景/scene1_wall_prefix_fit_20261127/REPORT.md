# scene1 前缀硬余量与稀疏圆拟合复测（2026-11-27）

[原始数据](../../../../results/45_wall_prefix_fit_20261127/) · [预设门槛](../../../../results/45_wall_prefix_fit_20261127/CRITERIA.md) · [机器评估](../../../../results/45_wall_prefix_fit_20261127/assessment.json) · [冻结源码](../../../../results/45_wall_prefix_fit_20261127/snapshot_final/)

## 结论

**本轮未封板，工作区保留未验收实验候选。** 本轮实际结果如下；图片中的预期提升不能替代测量。真机尚未接入，未执行硬件 dry-run。

| 组别 | 完成 / 计划 | 到达 | 最小净距估计 m | 最低采纳率 | 最大单轮 P95 ms | 硬门槛失败轮数 |
|---|---:|---:|---:|---:|---:|---:|
| final | 12/12 | 12/12 | -0.018 | 66.1% | 126.7 | 1 |
| impaired | 4/4 | 4/4 | 0.185 | 73.2% | 114.7 | 0 |

采纳率目标为 90%–95%+；95% 以下单列复核，不能以平均数或到达率掩盖净距失败。硬门槛为到达、各障碍净距 ≥0.02 m、P95 <150 ms、匹配 NEES95 覆盖 ≥90%、真实重现捕获及速度上限恢复 ≤1 s。墙体误检、拆圆和容量遗漏另列诊断。

## 修改与诊断

1. `integration/solver.py` 保留整个预测时域的 0.1 m 名义净距硬底线，仅前 3 步额外加入 `3*dt*(v_cap+||v_obstacle||)` 相对位移余量。机会净距超出底线部分仍由原有高权重 slack 代价处理。首步 2 cm、slack、独立连续几何、过期和输入约束守卫保持原实现。
2. 墙体动态 profile 的圆拟合径向 RMS 上限设为 0.025 m，横向点集标准差下限设为 0.010 m。保持 `circles_from_visibles=true`、真实点最小二乘拟合、半径与墙背侧筛选。
3. 单改上述阈值仍有 1.9 s 重现延迟：0.025/0.010 与 0.030/0.008 两组、以及临时关闭完全可见筛选的对照均未解决。诊断发现原补丁硬编码至少 6 点才拟合，而当前仿真雷达仅 360 束，约 1°/束，4–4.5 m 处圆柱仅约 5–6 个返回点。新增向后兼容 `min_circle_fit_points`：默认 6、下限 4，当前 profile 用 4。默认六点配置不变，三点不能绕过最低限制。
4. 编译实际 C++ 检测例程的回归覆盖五点含噪圆弧、六点默认拒绝、噪声直墙拒绝、三点拒绝。未修改 ftol、85 ms 内部截断、外部 150 ms 预算或变量结构；未重新采用上一轮失败的预算/提交调参。

探索失败数据完整保存在 [exploration](../../../../results/45_wall_prefix_fit_20261127/exploration/)，不计入正式 12+4 轮。补充点数修复后重新做三组 shadow，再冻结 104 份源码/资源及提取器源码；各轮记录实际库哈希。

## 最终 shadow

| 组别 | 近似可见样本 | 原始单圆 | 拆圆 | 未匹配动态 | 靠墙未匹配动态 | 静态容量遗漏 | NEES95 覆盖 | P95 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| [mixed_shadow](../../../../results/45_wall_prefix_fit_20261127/mixed_shadow/) | 444 | 444 | 0 | 0 | 0 | 0 | 100.0% | 91.3 |
| [restored_occlusion_shadow](../../../../results/45_wall_prefix_fit_20261127/restored_occlusion_shadow/) | 283 | 211 | 0 | 0 | 0 | 0 | 100.0% | 48.8 |
| [noisy_shadow](../../../../results/45_wall_prefix_fit_20261127/noisy_shadow/) | 440 | 440 | 0 | 0 | 0 | 0 | 100.0% | 91.1 |

固定视角反复遮挡以中心视线由墙挡住→可见为起点，逐次核对 active 真值匹配；初次出生另列。速度上限提前恢复不能当成重现识别证据。

| 事件 | 中心重现仿真时间 s | active 捕获延迟 s | 上限恢复延迟 s | 重现前已恢复上限 |
|---|---:|---:|---:|---|
| 首次出现 | 3.446 | 0.100 | 0.000 | True |
| 重现 | 11.846 | 0.100 | 0.000 | True |
| 重现 | 20.146 | 0.200 | 0.000 | True |
| 重现 | 28.546 | 0.400 | 0.000 | True |
| 重现 | 36.946 | 0.300 | 0.000 | True |
| 重现 | 45.346 | 0.300 | 0.000 | True |

## 全部独立闭环轮次

| 组别/场景 | 到达 | 采纳率 | 动态最小净距 m | 墙净距 m | P95 ms | NEES95 | 靠墙未匹配动态 | 拆圆 | 硬失败项 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| [final/crossing_01](../../../../results/45_wall_prefix_fit_20261127/final/crossing_01/) | 是 | 66.1% | 0.078 | 0.497 | 109.2 | 100.0% | 38 | 0 | 无 |
| [final/crossing_02](../../../../results/45_wall_prefix_fit_20261127/final/crossing_02/) | 是 | 73.3% | 0.209 | 0.532 | 109.8 | 100.0% | 0 | 0 | 无 |
| [final/crossing_03](../../../../results/45_wall_prefix_fit_20261127/final/crossing_03/) | 是 | 69.9% | 0.097 | 0.538 | 115.4 | 100.0% | 0 | 0 | 无 |
| [final/dual_01](../../../../results/45_wall_prefix_fit_20261127/final/dual_01/) | 是 | 97.8% | 0.414 | 1.410 | 92.7 | 100.0% | 22 | 0 | 无 |
| [final/dual_02](../../../../results/45_wall_prefix_fit_20261127/final/dual_02/) | 是 | 77.6% | -0.018 | 1.065 | 104.2 | 100.0% | 7 | 0 | clearance |
| [final/dual_03](../../../../results/45_wall_prefix_fit_20261127/final/dual_03/) | 是 | 78.3% | 0.157 | 0.546 | 115.1 | 100.0% | 24 | 1 | 无 |
| [final/mixed_01](../../../../results/45_wall_prefix_fit_20261127/final/mixed_01/) | 是 | 73.8% | 0.246 | 0.564 | 103.7 | 100.0% | 8 | 0 | 无 |
| [final/mixed_02](../../../../results/45_wall_prefix_fit_20261127/final/mixed_02/) | 是 | 71.3% | 0.193 | 0.525 | 107.3 | 100.0% | 8 | 0 | 无 |
| [final/mixed_03](../../../../results/45_wall_prefix_fit_20261127/final/mixed_03/) | 是 | 68.9% | 0.152 | 0.846 | 126.7 | 100.0% | 8 | 0 | 无 |
| [final/occlusion_01](../../../../results/45_wall_prefix_fit_20261127/final/occlusion_01/) | 是 | 99.3% | 1.559 | 1.667 | 44.4 | 100.0% | 7 | 0 | 无 |
| [final/occlusion_02](../../../../results/45_wall_prefix_fit_20261127/final/occlusion_02/) | 是 | 100.0% | 1.579 | 1.676 | 56.8 | 100.0% | 7 | 0 | 无 |
| [final/occlusion_03](../../../../results/45_wall_prefix_fit_20261127/final/occlusion_03/) | 是 | 99.4% | 1.622 | 1.680 | 62.1 | 100.0% | 8 | 0 | 无 |
| [impaired/crossing_01](../../../../results/45_wall_prefix_fit_20261127/impaired/crossing_01/) | 是 | 74.3% | 0.251 | 0.529 | 103.7 | 100.0% | 0 | 1 | 无 |
| [impaired/dual_01](../../../../results/45_wall_prefix_fit_20261127/impaired/dual_01/) | 是 | 78.9% | 0.226 | 0.576 | 106.7 | 100.0% | 0 | 0 | 无 |
| [impaired/mixed_01](../../../../results/45_wall_prefix_fit_20261127/impaired/mixed_01/) | 是 | 73.2% | 0.185 | 0.506 | 114.7 | 100.0% | 39 | 0 | 无 |
| [impaired/occlusion_01](../../../../results/45_wall_prefix_fit_20261127/impaired/occlusion_01/) | 是 | 96.1% | 1.594 | 1.661 | 89.5 | 100.0% | 37 | 0 | 无 |

![逐轮采纳、净距与耗时](../../../../results/45_wall_prefix_fit_20261127/figures/trials.png)

## 感知与拒收明细

下面保留未匹配/缺失、静动态分类与求解拒收计数。计数单位是目标-帧或事件，不是独立障碍数量；几何可见性用墙盒与三条射线近似，部分可见不保证有足够点完成圆拟合。

| 轮次 | 近似可见但无原始圆 | 全部未匹配动态 | 静柱 active 为动态 | 运动柱被归静态 | 静态容量遗漏 | 动态容量遗漏 |
|---|---:|---:|---:|---:|---:|---:|
| final/crossing_01 | 1 | 38 | 0 | 68 | 0 | 0 |
| final/crossing_02 | 0 | 0 | 0 | 32 | 0 | 0 |
| final/crossing_03 | 3 | 0 | 0 | 28 | 0 | 0 |
| final/dual_01 | 13 | 22 | 0 | 108 | 0 | 0 |
| final/dual_02 | 6 | 7 | 0 | 114 | 0 | 0 |
| final/dual_03 | 9 | 43 | 0 | 128 | 0 | 0 |
| final/mixed_01 | 0 | 8 | 0 | 39 | 0 | 0 |
| final/mixed_02 | 0 | 8 | 0 | 36 | 0 | 0 |
| final/mixed_03 | 1 | 8 | 10 | 40 | 0 | 0 |
| final/occlusion_01 | 0 | 7 | 0 | 0 | 0 | 0 |
| final/occlusion_02 | 0 | 7 | 0 | 0 | 0 | 0 |
| final/occlusion_03 | 0 | 8 | 0 | 0 | 0 | 0 |
| impaired/crossing_01 | 0 | 7 | 0 | 33 | 0 | 0 |
| impaired/dual_01 | 11 | 0 | 0 | 123 | 0 | 0 |
| impaired/mixed_01 | 9 | 39 | 1 | 61 | 0 | 0 |
| impaired/occlusion_01 | 0 | 37 | 0 | 0 | 0 | 0 |

求解拒收原因（监督层计数；底层 fallback 另见每轮 controller.jsonl）：

- `final/crossing_01`：`{"safety guard: static_hard_floor_guard": 12, "solver failure": 120}`。
- `final/crossing_02`：`{"solver failure": 69, "safety guard: static_segment_guard": 6}`。
- `final/crossing_03`：`{"safety guard: static_hard_floor_guard": 1, "solver failure": 87, "safety guard: repaired_constraint_guard": 1}`。
- `final/dual_01`：`{"result rejected: solve_timeout,prediction_expired": 1, "solver failure": 6}`。
- `final/dual_02`：`{"solver failure": 69, "result rejected: prediction_expired": 1}`。
- `final/dual_03`：`{"result rejected: solve_timeout,request_state_stale,solver_failed,plan_expired,prediction_expired,control_sequence": 1, "solver failure": 81, "safety guard: static_segment_guard": 4, "result rejected: prediction_expired": 7}`。
- `final/mixed_01`：`{"solver failure": 56, "result rejected: prediction_expired": 1, "safety guard: static_segment_guard": 21, "safety guard: static_hard_floor_guard": 1, "result rejected: superseded_or_revoked": 1}`。
- `final/mixed_02`：`{"safety guard: static_hard_floor_guard": 1, "solver failure": 70, "safety guard: static_segment_guard": 15, "result rejected: superseded_or_revoked": 1}`。
- `final/mixed_03`：`{"solver failure": 89, "safety guard: static_segment_guard": 1, "result rejected: prediction_expired": 4}`。
- `final/occlusion_01`：`{"solver failure": 1}`。
- `final/occlusion_02`：`{}`。
- `final/occlusion_03`：`{"solver failure": 1}`。
- `impaired/crossing_01`：`{"solver failure": 49, "result rejected: prediction_expired": 12, "safety guard: static_segment_guard": 11}`。
- `impaired/dual_01`：`{"safety guard: static_segment_guard": 8, "solver failure": 51, "result rejected: prediction_expired": 7, "safety guard: static_hard_floor_guard": 1, "result rejected: solve_timeout,prediction_expired": 1}`。
- `impaired/mixed_01`：`{"safety guard: static_hard_floor_guard": 1, "solver failure": 72, "result rejected: prediction_expired": 18, "result rejected: superseded_or_revoked": 3}`。
- `impaired/occlusion_01`：`{"result rejected: prediction_expired": 5, "solver failure": 3}`。

## 同版本、复现与边界

正式组顺序独立启动，世界停止后才离线评估，没有将全量测试/离线评估与下一轮性能实验并行。使用 `--continue-after-failure` 完成诊断矩阵；失败保留，继续仿真不表示验收通过。

```bash
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source runtime_ros/install/setup.bash
python3 sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py --output results/my_prefix_nominal --repetitions 3
python3 sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py --output results/my_prefix_impaired --repetitions 1 --impaired
```

提取器需依序应用五份补丁并重建；见[运行指南](../../../06_场景验证/墙体与动态验证.md)。轻扰动采用有限有效测距 0.01 m 标准差 Gaussian 噪声、保留采集时间戳、仿真时间 50 ms 延迟；可靠 QoS relay 的收发/丢帧/实际年龄统计见机器评估。

正常 L 墙使用同一合法路径、峰值速度 0.45 m/s、峰值加速度 0.3375 m/s²、CV 基础 q=0.4，不代替高机动压力测试。净距为 0.3 m 机器人圆与真实 0.2 m 目标圆、采样轨迹分段线性插值估计；墙体用地图占用盒。未包含接触传感器、定位误差或采样间加速度界。NEES 只统计门控匹配样本，漏检另报。

真机仅完成[无驱动接入准备](../../../06_场景验证/真机无驱动准备.md)与源码分支核对；没有实际实车输入、话题/TF 映射和硬件运行证据，未执行真机 dry-run。

## 回归与剩余工作

具体回归、同版本校验和最终验收判定见本轮 validation.json；若存在硬门槛失败或显著低采纳率，本轮保持未封板。

本轮未封板。工作区保留本轮请求的实验候选，冻结快照和失败数据均可复核；不能将当前控制器当作已验收的运动基线。launch 默认仍为禁驱动/影子模式。

### 失距与低采纳率复核

无噪声 `dual_02` 在 t=22.6558 s 达到最小动态净距 −0.017866 m：机器人圆心约 (−0.2954, 1.6821)，r3_a 圆心约 (−0.2953, 1.2000)，中心距离约 0.4821 m，小于两圆半径和 0.5 m。该轮共有 66 次 static_solve_budget；最接近前后目标持续作为 active 动态轨迹匹配，没有出现失联或被归静态。邻近结果持续超时拒收，车辆进入扫掠路径后仅制动并不足以避免目标接近。完整事件邻域保存在 diagnostics.json。

这说明本轮的前三步硬余量、后续 0.1 m 均值底线，尚不足以确保实际闭环始终留有可执行的安全退路。它也不能用来证明原来的全部拒收都是数学无解；本轮仍实际触发 85 ms 截断、求解失败和连续几何守卫。按本轮要求未再调整 ftol、预算或变量消元，也没有降低独立守卫来追求采纳率。

crossing 三轮采纳率 66.1%–73.3%，mixed 三轮 68.9%–73.8%，不是可忽略的少量贴墙等待；11/16 轮低于 90%。下一步需要对照实际进入扫掠带前的最后可执行计划、备用制动占位、候选可行性与静态连续守卫，处理能进入却无法安全等待/退出的状态。本轮没有完成这项闭环修复。

### 运动感知仍有残留

最终静止 shadow 均未出现未匹配动态或拆圆，但运动组无噪声仍有 156 个未匹配动态样本（137 个近墙）、1 个近似可见拆圆；轻扰动组有 83 个未匹配动态样本（76 个近墙）、1 个拆圆。未匹配来源复核显示多数相关 ID 在整个录制中从未匹配真实圆柱，不能全部解释为真实目标滑行。例如加噪 mixed 的 lidar_3 有 15 个 active 和 24 个 coasting 未匹配样本；无噪声 mixed_03 的静柱出现 10 个 active 被归动态样本，加噪 mixed 为 1 个。详见 unmatched_origins.json。

因此尚未达到墙体零动态误检、加噪不拆圆/漏检的目标。来源审计仍是 0.6 m 门控几何关联，不是真实身份标签；表中的运动柱被归静态按模型名计数，包含往返端点低速期，不能逐帧直接等同错误分类。需要进一步区分局部墙弧/墙角、短暂伪拟合和真正低速圆柱，保持真实目标几何。

### 验证记录

457 项回归全部通过（0 跳过，3 条既有 SciPy bounds clipping 警告）。五份补丁可依序从干净外部上游重建，并与实际运行副本源码逐字节一致。16 轮控制源码、配置和提取器库哈希一致，104 个冻结文件与当前工作区一致；这些软件核验不代替净距与感知门槛。

[回归日志](../../../../results/45_wall_prefix_fit_20261127/tests.log) · [同版本审计](../../../../results/45_wall_prefix_fit_20261127/validation.json) · [失距事件](../../../../results/45_wall_prefix_fit_20261127/diagnostics.json) · [未匹配来源](../../../../results/45_wall_prefix_fit_20261127/unmatched_origins.json) · [补丁重建校验](../../../../results/45_wall_prefix_fit_20261127/patch_validation.json)
