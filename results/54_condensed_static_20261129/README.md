# 全量静态圆解析消元与 KS 聚合验证（2026-11-29）

当前已完成最终批次 16 轮，安全到达 16 轮。门槛沿用现有评估器：到达目标、动态与墙体最小模型净距均 ≥0.02 m。

## 实现与数学边界

- 在线雷达模式使用全部输入静态圆，不做 Top-K，也不进行可达距离裁剪。非雷达模式保留显式松弛参考实现，用于既有离线公式回归。
- 将每个静态松弛精确代入 `s*=max(0, robot_radius+radius+d_min+knot_margin-distance)`；原平方松弛代价及其解析梯度完整保留。动态预测、Monte Carlo 样本、自适应 θ、SRM、动态机会约束公式未改。
- 有限静态松弛上界转为对应距离下界；与原执行段不恶化条件、全时域 hard_gap 一起，用**未除以 M**的稳定 LogSumExp 聚合成每步一条约束。β=max(100, ln(M)/0.001)，因此聚合值始终不大于真实最小间隙，额外保守量最多 1 mm。松弛消元精确等价；聚合约束略微收紧可行域，并非整个 NLP 严格等价。
- 静态优化变量从 M×N 降为 0，静态约束从 M×N 降为 N。全部静态圆逐次参与代价与约束计算。此处“全部”指传给求解器的场景；上游原有 ROI/容量策略仍在，其遗漏会标记可见性不完整。
- 保留全量 `static_segment_clearance` / `static_escape_violation` 的连续线段检查、输入和速度检查、动态余量检查。求解前预置的候选也必须完整通过这些检查；预算接管仍报告 status=9、solver_success=false，不伪装为收敛。
- `config.yaml` / `integration_config.yaml` 与 Stage 1、预测和风险源码保持不变，场景速度仍为当前 0.28 m/s，控制前进约束保持不变。

## 验证中定位并修复的问题

只改求解器的 `pilot/dual_01` 虽到达，r3_b 净距仍为负。原始雷达在移动圆柱表面拟合出约 0.15–0.20 m 短弦，桥接器却用配置 spacing=1 m 统一生成半径 0.5 m 静态圆。原始记录和失败结果完整保留。

修复两处：只有被本帧活跃、速度≥0.12 m/s 动态轨迹完整包含的短线段/原始圆拟合才可去重；保留长墙、仅相交几何、独立静态轨迹、暂失/暂定/陈旧轨迹附近几何。离散圆半径改用实际相邻采样间距的一半，仍完整覆盖整条观测线段，避免把短弦夸大为大静态柱。原始 world_raw 发布不改，过滤没有读取 Gazebo 真值。

| 阶段 | 到达 | r3_b 最小净距/m | 墙体最小净距/m | 接受率 | 求解P95/ms |
|---|---:|---:|---:|---:|---:|
| pilot | True | -0.086 | 0.837 | 67.9% | 93.8 |
| geometry_fix | True | 0.343 | 0.578 | 100.0% | 88.6 |

![轨迹、QP 耗时与最小净距对比](validation_overview.png)

## 四场景最终重复验证

每轮新建隔离世界，使用项目现有 `run_wall_dynamic_suite.py`、`run_wall_smoke.py` 和 `evaluate_wall_dynamic.py`。正常每场景 3 轮；加噪每场景 1 轮（扫描噪声 0.01 m、延迟 0.05 s）。真值只供录制后独立评估使用。到达用时从首个求解请求计时，P95 列取各轮 P95 最大值。

| 批次 | 场景 | 安全到达 | 最小圆柱净距/m | 最小墙距/m | 最大P95/ms | 最低接受率 | 到达用时/s |
|---|---|---:|---:|---:|---:|---:|---:|
| nominal | crossing | 3/3 | 0.424 | 1.334 | 74.2 | 99.2% | 22.22–24.58 |
| nominal | dual | 3/3 | 0.389 | 0.826 | 79.7 | 100.0% | 47.29–69.53 |
| nominal | mixed | 3/3 | 0.405 | 1.252 | 64.3 | 100.0% | 22.95–25.20 |
| nominal | occlusion | 3/3 | 1.686 | 1.682 | 44.6 | 100.0% | 19.61–19.95 |
| impaired | crossing | 1/1 | 0.455 | 1.454 | 58.2 | 100.0% | 22.33–22.33 |
| impaired | dual | 1/1 | 0.214 | 0.508 | 90.2 | 93.3% | 47.41–47.41 |
| impaired | mixed | 1/1 | 0.325 | 1.000 | 87.6 | 100.0% | 29.94–29.94 |
| impaired | occlusion | 1/1 | 1.767 | 1.695 | 42.6 | 100.0% | 19.57–19.57 |

## 剩余问题

本批次负间隙已消除，但绕行和所有求解失败尚未完全消除。正常 dual 到达用时为 47.29–69.53 s。加噪 dual 接受率为 93.3%，有 21 次预算耗尽且无可用安全候选、7 次 SLSQP 报告约束不相容、3 次预测过期拒收；这些记录全部保留。预算耗尽标签不能单独证明剩余原因仍是静态维数。本轮保持现有目标函数和运动学，没有追加后绕/近终点策略来掩盖这些剩余现象。

## 接管与拒收明细

接受率是控制器接收率，不能当作 SLSQP 收敛率；以下单独保留所有预算与逃逸候选计数。

| 批次/轮次 | 正常收敛结果 | 预算候选 | 逃逸候选 | 其他回退 | 控制器拒收 |
|---|---:|---:|---:|---|---|
| nominal/crossing_01 | 228 | 3 | 0 | 无 | 无 |
| nominal/crossing_02 | 234 | 6 | 4 | 无 | {'result rejected: prediction_expired': 2} |
| nominal/crossing_03 | 221 | 1 | 0 | 无 | 无 |
| nominal/dual_01 | 459 | 9 | 5 | 无 | 无 |
| nominal/dual_02 | 676 | 15 | 3 | 无 | 无 |
| nominal/dual_03 | 467 | 14 | 1 | 无 | 无 |
| nominal/mixed_01 | 246 | 3 | 2 | 无 | 无 |
| nominal/mixed_02 | 227 | 2 | 1 | 无 | 无 |
| nominal/mixed_03 | 250 | 1 | 1 | 无 | 无 |
| nominal/occlusion_01 | 198 | 0 | 1 | 无 | 无 |
| nominal/occlusion_02 | 198 | 0 | 1 | 无 | 无 |
| nominal/occlusion_03 | 196 | 0 | 1 | 无 | 无 |
| impaired/crossing_01 | 222 | 1 | 0 | 无 | 无 |
| impaired/dual_01 | 376 | 43 | 15 | {'static_solve_budget': 21, 'solver_failure': 7} | {'result rejected: prediction_expired': 3, 'solver failure': 28} |
| impaired/mixed_01 | 277 | 17 | 5 | 无 | 无 |
| impaired/occlusion_01 | 197 | 0 | 0 | 无 | 无 |

## 维数与耗时基准

固定 N=20、无动态障碍；包含 NumPy 解析求值和最多 5 次 SLSQP 迭代，计时为本机实测，不是实时上界或两种求解轨迹完全一致的声明。100 圆显式 QP 未运行。

| 静态圆 | 形式 | 总变量 | 静态约束 | 求值中位数/ms | SLSQP每迭代/ms |
|---:|---|---:|---:|---:|---:|
| 0 | explicit | 40 | 0 | 0.200 | 0.438 |
| 0 | condensed | 40 | 0 | 0.139 | 0.408 |
| 3 | explicit | 100 | 60 | 0.177 | 1.497 |
| 3 | condensed | 40 | 20 | 0.196 | 0.584 |
| 9 | explicit | 220 | 180 | 0.194 | 10.226 |
| 9 | condensed | 40 | 20 | 0.218 | 0.622 |
| 20 | explicit | 440 | 400 | 0.286 | 74.620 |
| 20 | condensed | 40 | 20 | 0.247 | 0.783 |
| 100 | condensed | 40 | 20 | 0.487 | 1.171 |

## 回归、证据与复现

- `pytest_complete.log`：512 项全部通过；覆盖显式消元代价等价、解析梯度、KS 下界和误差界、0/1/4/20/100 圆维数、第四个障碍物阻挡、100 圆窄通道完整求解、首次回调前超时、全量安全检查、短弦回归和线段覆盖。
- `pytest_with_simulation.log` 保留一次并发测试的环境失败：测试固定绑定的 DDS 230 域端口正被本轮仿真占用。仿真退出后完整重跑，未修改测试或绕过检查。
- `offline.json`：8 个 Stage 1 用例和 2 个集成用例全部到达；`protected_sources.json` 验证 20 个配置/算法文件未改。
- 最终批次与几何修复轮共 17 轮的源码清单均与当前运行源码一致，见 `final_source_verification.json`。
- `before/`、`after/`、SHA256 清单保存本轮修改前后源码；各 trial 保存配置、源码清单、controller.jsonl、recording.jsonl、summary.json。`comparison.json` 保存完整数值。
- 重建本报告：`python3 results/54_condensed_static_20261129/summarize.py`。耗时基准：`OPENBLAS_NUM_THREADS=1 python3 tools/benchmark_condensed_static.py --output /tmp/condensed_benchmark.json`。
- 重新运行仿真须使用新输出目录：加载 ROS/感知/本仓库 overlay 后，`python3 sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py --output /tmp/new_condensed_suite --repetitions 3 --continue-after-failure`。加 `--impaired` 验证噪声与延迟；用空闲的 `--domain` / `--port`。

这些结果是有限仿真样本，不是任意地图或感知误差下的安全证明。模型净距采用圆形车体和采样里程计/障碍轨迹插值，没有接触传感器或定位误差上界。本轮未扩展全局规划、额外绕行策略或新的终点初始化，也未执行实车实验。
