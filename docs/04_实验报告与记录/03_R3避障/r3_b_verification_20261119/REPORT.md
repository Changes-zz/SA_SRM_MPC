# R3-B 控制时序修复与 Gazebo 验收报告（2026-11-19）

## 1. 验收结论

**结论：R3-B 尚不通过整体验收。**

- **已通过项**：
  - 单障碍物横穿（`crossing`、`0.12 m/s`）稳定到达目标（最终误差 `0.0276 m`，最小采样中心距 `1.0675 m`，零非预期降速，零租约越期）。
  - 双动态障碍物（`dual`、`0.12 m/s`）双路预测实现 `0.0 ms` 同相发布并稳定到达目标（最终误差 `0.0970 m`，最小采样中心距 `1.0921 m`，`replacement_skipped` 从 `305` 降至 `0`，`prediction_recovery_started` 从 `2` 降至 `0`，零租约越期）。
  - 关键故障注入（`fault_worker_timeout`、`fault_prediction_expiry`）均可在约 `0.12–0.14 s` 内安全停车，并在故障恢复后 `1.18–1.59 s` 恢复规划与控制，零车轮非预期启动、零租约越期。
  - 完整自动化回归通过：`tests`（169 passed）与 ROS/Gazebo 集成测试（161 passed），共计 **330 项通过**。
- **未通过项**：
  - 迎面动态避障（`head_on_012`、`head_on_025`、`head_on_long` @ `0.25 m/s`）均触发 `0.5 m` 观察器碰撞中止包络（实测最小采样中心距 `0.4963–0.4976 m`），未到达目标。
  - 注：Gazebo 中障碍物使用可视模型，中心距为异步状态与障碍物采样值；中止代表触及设定的 `0.5 m` 安全测试包络，而非物理接触仿真证明。

---

## 2. 本轮已完成修改（严格不改动 MPC 数学模型与安全门限）

所有改动保持 `output_lifetime = 0.2 s`、`first_step_slack_limit = 0.02`、`risk.weight = 2.0`、`d_safe = 0.5` 及核心优化模型不变，通过 `colcon` 编译并在 `/tmp/r3_a1_a2_build/install` 上完成全量复测：

1. **A1：求解失败 / 安全保护 / Worker 进程故障严格分层**
   - `sa_srm_mpc_ros/sa_srm_mpc_ros/core.py`：新增显式 `plan_retained` 状态标记，提取共享检查函数 `_request_checks()`，统一 `accept()` 与 `retain_after_linesearch_failure()` 的时序/预测有效性复核逻辑。
   - `sa_srm_mpc_ros/sa_srm_mpc_ros/node.py`：分解 `on_result` 为 `_handle_failed_result`、`_publish_plan_handoff`、`_emit_result_trace`。非负状态的普通 `solver_failure` 若旧计划在最新状态与预测下复核安全则在原租约期内继续沿用，否则以 `solver_failure_stop` 立即停车并重规划（**不再误触发 1 秒 `WorkerRecovery`**）；安全保护拒绝（`first_step_slack_guard` / `first_step_mean_gap_guard` / `status8_repair_guard`）走 `safety_guard_stop` 立即停车并重规划；仅真正 worker 超时/崩溃（`status < 0` 或 `solve_timeout`）保留 1 秒 `WorkerRecovery`。
2. **A2：Worker 子进程预加载消除首帧冷启动超时**
   - `sa_srm_mpc_ros/sa_srm_mpc_ros/worker.py`：新增 `_preload_stage4()`，在子进程初始化时预先构造 `ShadowEngine` 并执行 1 次远场预热求解（随即清空 `seed_solver._last_controls` 与 `last_slack` 状态），通过 `wait_ready()` 就绪后再由 `SafeMPC.__init__` 注册订阅与定时器。
3. **双障碍物预测同相校准与可落盘准入控制**
   - `sa_srm_mpc_ros/sa_srm_mpc_ros/obstacle_prediction_node.py`：`PredictionNode` 10 Hz `stamped` 采样改用共享时间网格 `math.floor(t / self.period + 1e-6)`，消除 `r3_a` 与 `r3_b` 因各自首包偏移导致的 `20/80 ms` 相位差。
   - `sa_srm_mpc_ros/sa_srm_mpc_ros/node.py`：`_submit_due()` 前置检查 `_obstacles_for_state()`（避免无效递增 `plan_id`），并按 `ros + 0.1 + solve_reserve <= prediction_deadline` 过滤注定超期的求解请求（复用现役计划同截止期时额外保留 `0.05 s` 余量）；同时在 `on_result` 中通过 `must_stop` + `_maybe_trigger_prediction_recovery` 防止过时理由误触发预测恢复。
4. **规划交接速度初值连续性修正**
   - `sa_srm_mpc_ros/sa_srm_mpc_ros/core.py`：`Supervisor.accept()` 仅在 `prior_plan is None or self.sent_ros is None` 时从里程计低速实测值 `s.v` 重置 `v_cmd`，避免局部交接与 `deferred` 周期把命令速度拉回停滞态。

---

## 3. 已解决与仍未解决的问题

### 已解决
- **首次冷启动超时**：`crossing` 首帧耗时从改前 `196.79 ms`（超时拒绝 + 1 次 `WorkerRecovery`）降至 `45.45 ms`（直接采纳）；`fault_prediction_expiry` / `fault_worker_timeout` 首帧 `28.49 / 27.08 ms`（均一次通过）。
- **普通 SLSQP 失败误入 1 秒停机锁定**：`head_on_012` 中 `solver_failure` 次数由改前 `24` 次触发 `16` 次 `WorkerRecovery` 降至本轮 `16` 次仅触发 `1` 次真实超时的 `WorkerRecovery`；`head_on_025` 与 `head_on_long` 期间多次 `solver_failure` 与 `first_step_slack_guard` 均按无锁停车路径立即重规划。
- **双障碍物异步相位差与无效并发请求风暴**：`dual` 场景双预测帧间时间差由 `20.0 / 80.0 ms` 降为恒定 `0.0 ms`；提交请求从 `795` 降至 `433`，`replacement_skipped` 从 `305` 降至 `0`，`prediction_expired` 拒绝由 `13` 降至 `3`，`result_rejection_stop` 由 `7` 降至 `0`，`prediction_recovery_started` 由 `2` 降至 `0`。

### 仍未解决
- **迎面局部最优停滞与实测计算裕度耦合问题**：
  1. `head_on` 短距离场景（目标 `(1, 0)` 位于来向障碍物路径 `(2.2 - 0.08t, 0)` 上）受 Goal Cost 与 Risk Cost 相对尺度限制，在 `0.12` 与 `0.25 m/s` 下均倾向先减速停在 `x ≈ 0.22–0.34 m` 附近等待或小幅摆动，无法绕出直至来向障碍物逼近 `0.5 m`（符合 `SA_SRM_MPC_算法实现任务书.md` §10 问题 7、问题 10 所指的 Goal-Oriented MPC 局部最优现象）。
  2. `head_on_long`（`0.25 m/s`、目标 `(4, 0)`）虽证明了长直道无目标点重叠时的可绕行性（离线闭环 `20` 步时域 3/3 到达），但真实 Gazebo 运行时仍受以下实时约束卡死：
     - `ros = 10.17 s` 发生 1 次 `0.129 s` `solve_timeout` 触发 1 秒 `WorkerRecovery`；
     - 在 `13.21–16.41 s` 规避接近段，单次求解耗时上升至 `74–88 ms`，与下一帧 `100 ms` 预测有效期叠加后触发 4 次 `result_rejection_stop`（`prediction_expired`）与 1 次 `watchdog_stop` 降速归零；
     - 机器人在 `17.45 s` 仅横向偏移至 `(x = 1.993 m, y = -0.077 m, θ = -1.244 rad)`，随后动态避障约束首步松弛超过 `0.02` 门限并伴随连续状态 8 线搜索失败，机器人停留在 `x ≈ 1.99 m` 直至触及 `0.4976 m` 中止。

---

## 4. 三阶段 Gazebo 实测汇总对照

数据来源：`results/17_r3_runtime_verification_20261119`（改前基线）、`results/18_r3_a12_gazebo_20261119`（A1/A2 初始态）、`results/19_r3_b_verification_20261119`（本轮最终态）。

### 4.1 运动场景核心指标

| 阶段 | 场景（速度上限） | 结果 | 最大位移 (m) | 最终误差 (m) | 最小采样中心距 (m) | 采纳/结果数 | 首帧耗时 (ms) | 求解 P50 / P95 / Max (ms) | `zero_drops` | 租约越期 |
|---|---|---|---|---|---|---|---|---|---|---|
| 改前 (`17`) | `crossing` (`0.12`) | **通过** | 1.0247 | 0.0299 | 1.0817 | 563 / 565 | 196.79 (拒) | 14.27 / 25.30 / 196.79 | 0 | 0 |
| A1/A2 (`18`) | `crossing` (`0.12`) | **通过** | 1.0619 | 0.0624 | 1.0593 | 612 / 612 | 38.64 (采纳) | 14.80 / 24.72 / 58.66 | 0 | 0 |
| **终版 (`19`)** | `crossing` (`0.12`) | **通过** | 1.0234 | **0.0276** | **1.0675** | **403 / 403** | 45.45 (采纳) | 15.79 / 28.29 / 50.62 | **0** | **0** |
| A1/A2 (`18`) | `dual` (`0.12`) | 通过(含停顿) | 1.0765 | 0.0624 | 0.8898 | 444 / 457 | 56.80 (采纳) | 26.17 / 39.31 / 56.80 | 1 | 0 |
| **终版 (`19`)** | `dual` (`0.12`) | **通过** | 1.2537 | 0.0970 | **1.0921** | **430 / 433** | 79.01 (过时拒) | 25.29 / 47.44 / 79.01 | 1 (10.11s) | **0** |
| 改前 (`17`) | `head_on` (`0.12`) | 失败(中止) | 0.3531 | 0.6548 | 0.4996 | 244 / 284 | 169.73 (拒) | 11.58 / 41.14 / 169.73 | 0 | 0 |
| A1/A2 (`18`) | `head_on` (`0.12`) | 失败(中止) | 0.3318 | 0.6731 | 0.4976 | 253 / 282 | 15.37 (采纳) | 8.07 / 42.61 / 103.38 | 1 | 0 |
| **终版 (`19`)** | `head_on_012` (`0.12`) | 失败(中止) | 0.3421 | 0.6580 | 0.4972 | 157 / 176 | 10.26 (采纳) | 9.55 / 61.91 / 154.22 | 3 | 0 |
| **终版 (`19`)** | `head_on_025` (`0.25`) | 失败(中止) | 0.3462 | 1.0121 | 0.4963 | 156 / 180 | 80.57 (拒) | 37.19 / 84.13 / 133.40 | 4 | 0 |
| **终版 (`19`)** | `head_on_long` (`0.25`) | 失败(中止) | 1.9941 | 2.0090 | 0.4976 | 151 / 180 | 4.76 (采纳) | 10.92 / 87.47 / 135.82 | 6 | 0 |

### 4.2 异常事件、跳过次数与保护计数明细

| 阶段 | 场景 | 请求数 | `skipped` | `worker_rec` | `pred_rec` | `watchdog_stop` | `res_rej_stop` | `solver_fail_stop` | `safety_guard_stop` | `dual` 帧差 (ms) | 拒绝分布 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| 改前 (`17`) | `crossing` | 690 | 97 | 1 | 0 | 1 | 0 | 0 | 0 | - | timeout+exp:1, pred_exp:1 |
| A1/A2 (`18`) | `crossing` | 725 | 113 | 0 | 0 | 1 | 0 | 0 | 0 | - | 无 |
| **终版 (`19`)** | `crossing` | **403** | **0** | **0** | **0** | 1(结束) | **0** | **0** | **0** | - | 无 |
| A1/A2 (`18`) | `dual` | 795 | 305 | 0 | 2 | 3 | 7 | 0 | 0 | `20.0 / 80.0` | `prediction_expired`:13 |
| **终版 (`19`)** | `dual` | **433** | **0** | **0** | **0** | 1(10.11s) | **0** | **0** | **0** | **`0.0`** | `prediction_expired`:2, stale+exp:1 |
| 改前 (`17`) | `head_on` | 350 | 32 | **16** | 0 | 0 | 0 | 24 | 0 | - | solver_fail:24, sl_fail+exp:14, 其余超时/过期:2 |
| A1/A2 (`18`) | `head_on` | 354 | 39 | 0 | 2 | 2 | 0 | 21 | 8 | - | `solver failure`:21, `first_step_slack_guard`:8 |
| **终版 (`19`)** | `head_on_012` | 194 | 0 | 1 | 0 | 2 | 1 | 16 | 0 | - | `solver failure`:16, `prediction_expired`:2, timeout:1 |
| **终版 (`19`)** | `head_on_025` | 206 | 0 | 2 | 0 | 0 | 0 | 8 | 7 | - | `solver failure`:8, `first_step_slack_guard`:7, exp/timeout:9 |
| **终版 (`19`)** | `head_on_long` | 198 | 1 | 1 | 0 | 3 | 4 | 14 | 3 | - | `solver failure`:14, `first_step_slack_guard`:3, `prediction_expired`:11, timeout:1 |

### 4.3 故障注入与回调延迟（终版 `results/19`）

| 场景 | 结果 | 停车响应 (s) | 恢复时间 (s) | 采纳/结果 | 租约越期 | `on_obstacle` P95/Max (ms) | `on_result` P95/Max (ms) | `on_tick` P95/Max (ms) |
|---|---|---:|---:|---|---|---|---|---|
| `fault_prediction_expiry` | **通过** | **0.1167** | **1.1758** | 71 / 71 | 0 | 0.139 / 0.146 | 0.359 / 0.828 | 0.365 / 0.727 |
| `fault_worker_timeout` | **通过** | **0.1371** | **1.5949** | 72 / 73 | 0 | 0.135 / 0.151 | 0.328 / 0.615 | 0.404 / 0.830 |
| `crossing` | **通过** | - | - | 403 / 403 | 0 | 0.207 / 0.292 | 0.465 / 1.039 | 0.436 / 0.932 |
| `dual` | **通过** | - | - | 430 / 433 | 0 | 0.190 / 0.312 | 0.383 / 2.265 | 0.341 / 1.420 |

（注：此前改前基线 `results/17` 中 `dry_prediction` 为 `0.1467 / 1.1933 s`，`dry_worker` 为 `0.1270 / 1.5281 s`；本轮各场景回调 P95 均低于 `0.47 ms`。）

---

## 5. 离线时域与速度对照研究（路线 A 前置分析）

依据 [SA_SRM_MPC_算法实现任务书.md](../../../../SA_SRM_MPC_算法实现任务书.md) §5.2（第 937 行线速度约束 `0–1.0 m/s`），在不修改目标代价、风险权重、首步保护及 `0.2 s` 预测有效期的条件下，对 `0.12 / 0.25 m/s` × `20 / 40` 步时域 × 3 个随机种子（`17, 42, 73`）完成 24 组离线闭环对照（数据：`/home/changes/.gemini/antigravity/brain/b9464159-fbc6-4e75-8835-0b39eeed6474/scratch/offline_horizon_speed_compare.json`）：

| 场景 | 速度 (m/s) | 时域步数 | 结果统计 (`3` 种子) | 最小中心距范围 (m) | 绕行峰值 `|y|` (m) | 求解 P95 范围 (ms) | 单步 `>100 ms` 次数 |
|---|---:|---:|---|---|---|---|---|
| `head_on_short` | 0.12 | 20 | 3/3 `time_limit` (避开滞留) | 0.648–0.690 | 0.709–0.757 | 54.93–67.73 | 0 / 5 / 1 |
| `head_on_short` | 0.12 | 40 | 3/3 `time_limit` | 0.656–0.731 | 0.691–0.772 | 340.20–471.21 | 94 / 147 / 147 |
| `head_on_short` | 0.25 | 20 | 3/3 `time_limit` | 0.639–0.791 | 1.042–1.088 | 52.64–73.74 | 4 / 11 / 5 |
| `head_on_short` | 0.25 | 40 | 2/3 `time_limit`, **1/3 中止** | 0.498–0.928 | 0.095–0.954 | 204.75–**960.96** | 90 / 75 / 135 |
| `head_on_long` | 0.12 | 20 | 2/3 `goal`, **1/3 中止** | 0.498–0.651 | 0.399–0.678 | 66.90–70.81 | 3 / 3 / 5 |
| `head_on_long` | 0.12 | 40 | 3/3 `goal` | 0.649–0.673 | 0.668–0.691 | 382.74–409.91 | 89 / 96 / 92 |
| `head_on_long` | **0.25** | **20** | **3/3 `goal`** | **0.646–0.647** | **0.679–0.716** | **63.50–75.17** | **1 / 1 / 2** |
| `head_on_long` | 0.25 | 40 | 3/3 `goal` | 0.636–0.650 | 0.642–0.653 | 376.38–416.29 | 90 / 79 / 79 |

**关键结论**：
1. **`N = 40` 不满足实时要求**：求解 P95 达到 `204.7–471.2 ms`（极端退化 `961.0 ms`），远超 `0.1 s` 步长与 `0.2 s` 预测有效期。
2. **`0.25 m/s + N = 20` 在离线无时钟抖动假设下对 `head_on_long` 有效**（3/3 到达目标、0 拒收），但在 Gazebo 真实节点中一旦遇到单次 `solve_timeout`（`129 ms`）与接近段连续 `74–88 ms` 求解引发的 `prediction_expired` 停顿，仍会丢失横向避让时机并落入局部不可行区间。

---

## 6. 建议的后续最小研究方向

当前架构在横穿、双动态障碍物及故障安全保护上已验证稳定；要解决迎面场景的剩余未解问题，需进入**不修改物理约束前提下的专题排查**（需用户确认后执行）：
1. **数学与初始化侧**：在保留 `Goal-Oriented MPC` 模型的前提下，排查迎面对正零初猜时的对称局部最优与首步松弛突增问题（例如热启动/偏置初猜选择、Goal vs Risk 相对尺度标定），符合任务书 §10 问题 7、9、10 的排查顺序。
2. **实时求解加速侧**：针对迎面接近段 `74–88 ms` 的 SLSQP 耗时尖峰（距离超过 `100 ms` 租约期余量极小）分析 Jacobian / Monte Carlo 向量化计算瓶颈，在不延长 `0.2 s` 预测有效期的条件下压缩接近段 `P95` 耗时。

---

## 7. 轨迹图表与原始数据索引

- 场景轨迹图：
  - [横穿场景](../../../../results/19_r3_b_verification_20261119/crossing/experiment/r3_scene.png)
  - [双障碍物场景](../../../../results/19_r3_b_verification_20261119/dual/experiment/r3_scene.png)
  - [迎面 0.12 m/s](../../../../results/19_r3_b_verification_20261119/head_on_012/experiment/r3_scene.png)
  - [迎面 0.25 m/s](../../../../results/19_r3_b_verification_20261119/head_on_025/experiment/r3_scene.png)
  - [长直道迎面 0.25 m/s](../../../../results/19_r3_b_verification_20261119/head_on_long/experiment/r3_scene.png)
- 原始日志与审计结果目录：[results/19_r3_b_verification_20261119](../../../../results/19_r3_b_verification_20261119)
- 代码修改文件：
  - [core.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/core.py)
  - [node.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/node.py)
  - [worker.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/worker.py)
  - [obstacle_prediction_node.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/obstacle_prediction_node.py)
