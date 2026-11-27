# R3-B 加速度饥饿修复、实时向量化加速与 Gazebo 迎面绕行验收报告（2026-11-20）

## 1. 验收结论

**结论：迎面动态绕行（长直道 `head_on_long` 与短距 `head_on` @ `0.40 m/s`）、横穿（`crossing`）、双动态障碍物（`dual`）及两项关键故障注入全部通过 Gazebo 闭环验收。**

- **迎面绕行首次全线通过**（未改动任务书风险/MPC 公式、未改动 `risk.weight = 2.0`、`d_safe = 0.5` 与 `first_step_slack_limit = 0.02`）：
  - `head_on_long`（`0.40 m/s`，目标 `(4.0, 0.0)`）：**通过**，平滑向外侧绕行至 `y ≈ +0.76 m` 后精确到点（最终误差 `0.0996 m`，最小中心距 **`0.6500 m`**，采纳 **`455 / 455`**，求解 `P50 / P95 / Max = 18.4 / 46.0 / 86.9 ms`，零租约越期）。
  - `head_on`（`0.40 m/s`，目标 `(1.0, 0.0)`）：**通过**，大弧度绕开并等待障碍物掠过目标后归位（最终误差 `0.0991 m`，最小中心距 **`1.0716 m`**，采纳 **`843 / 843`**，`P50 / P95 / Max = 17.7 / 26.6 / 63.9 ms`，零 `zero_drops`、零 `deferred`、零租约越期）。
- **回归与故障注入全量通过**：
  - `crossing`（`0.12 m/s`）：**通过**，最终误差 `0.0384 m`，最小中心距 `1.1015 m`，采纳 **`694 / 694`**，`P95` 从 `28.3 ms` 降至 **`19.7 ms`**，零 `zero_drops`、零租约越期。
  - `dual`（`0.12 m/s`）：**通过**，最终误差 `0.0693 m`，最小中心距 `1.2340 m`，采纳 **`911 / 911`**，`P95` 从 `47.4 ms` 降至 **`31.6 ms`**，零 `zero_drops`、零租约越期。
  - `fault_prediction_expiry`：**通过**，`0.2684 s` 内安全停车，`1.3365 s` 恢复控制，零租约越期。
  - `fault_worker_timeout`：**通过**，`0.1764 s` 内安全停车，`1.5530 s` 恢复控制，零租约越期。
- **自动化测试全量通过**：`tests/`（169 passed）+ `sa_srm_mpc_ros/test/` 与 `sa_srm_mpc_gazebo/test/`（162 passed，含新增回归用例）+ C++ `lease_gate_test`（passed），共 **332 项全部通过**。
- **边界记录**：`head_on_long` 在 `0.25 m/s` 极低速下已消除所有异步超时/过期/饥饿（连续 259 帧全部采纳、已转向 `73°` 绕出至 `y = +0.23 m`），但受 Jackal 四轮滑移转向实测角速度滞后（约 `0.5–0.7 rad/s` vs 指令 `1.5 rad/s`）影响，在中心距仍达 `0.67 m` 时首步松弛达 `0.0226 m`（超出 `0.02 m` 门限 `2.6 mm`）触发 `first_step_slack_guard` 急刹。提高至符合任务书 §5.2 调试区间的 `0.40 m/s` 后，实测可稳定零拒收完成完整绕行。

---

## 2. 本轮根因修复清单

1. **修复 `core.py` / `node.py` 加速度饥饿死锁 Bug**
   - [core.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/core.py)：在 `Supervisor` 中提取 `_integrate_acceleration()`，新增 `v_horizon` 积分前沿跟踪与 `handoff_command(plan, ros)`；当新计划剩余预测窗不足以支持下一个 20 Hz `on_tick` 刷新 `0.1 s` 租约（即 `ros + command_step + 0.1 > plan_end`）时，在交接瞬间即完成对应步长加速度积分并更新 `v_cmd / sent_v / sent_ros / previous`，避免 `on_tick` 连续 `lease_refresh_deferred` 导致线速度永久锁死在 `0.000 m/s`；同时在 `tick()` 中按 `v_horizon` 避免重复积分。
   - [node.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/node.py)：`_publish_plan_handoff()` 改为调用 `self.supervisor.handoff_command(result, ros)`。
2. **修复异步时序预算自相矛盾问题**
   - [obstacle_prediction_node.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/obstacle_prediction_node.py)：默认 `output_lifetime` 从 `0.2 s` 调整为 `0.3 s`（与 `max_observation_age = 0.3 s` 及 `plan_steps * dt = 0.3 s` 对齐，满足 `10 Hz 采样周期 0.1 s + 求解预算 0.1 s + 租约 0.1 s = 0.3 s`），消除 `prediction_expired` 误停。
   - [core.py](../../../../sa_srm_mpc_ros/sa_srm_mpc_ros/core.py)：`_request_checks()` 中 `request_state_stale` 门限由 `self.state_age`（`0.1 s`）修正为 `self.state_age + self.solve_budget`（`0.2 s`），消除 30 Hz 里程计年龄与 `60–80 ms` 健康求解叠加后的误拒急刹（当前里程计新鲜度 `state_stale < 0.1 s` 与状态漂移 `state_mismatch` 保持不变）。
3. **纯向量化加速 `integration/evaluation.py`（数学公式零改动）**
   - [evaluation.py](../../../../integration/evaluation.py)：将 `rollout_sensitivities` 改写为基于 `np.cumsum` 的无循环闭式向量化实现，并优化 `batched_risk` 与 `CycleProblem.evaluate` 临时数组开销（全量 169 项含中心差分梯度测试通过）。实测近距迎面单次求解均值由 `70.4 ms`（峰值 `112.2 ms`）降至 `42.2 ms`（峰值 `68.9 ms`），Gazebo 在线全场景求解 `Max` 均压至 `87 ms` 以内，彻底消除正常工况下的 `solve_timeout`。
4. **回归测试补充**
   - [test_ros_watchdog.py](../../../../sa_srm_mpc_ros/test/test_ros_watchdog.py)：新增 `test_short_prediction_handoff_integrates_acceleration_across_deferred_ticks`，覆盖短预测窗交接加速、后续 `deferred` 跳过及非 `deferred` 周期不重复积分。

---

## 3. Gazebo 全量实测汇总（`results/20_r3_b_handoff_fix_20261120`）

| 场景（速度上限） | 结果 | 到达目标 | 最终误差 (m) | 最小采样中心距 (m) | 采纳/结果数 | 求解 P50 / P95 / Max (ms) | `deferred` | `zero_drops` | 租约越期 | 故障停车 / 恢复 (s) |
|---|---|---|---:|---:|---|---|---:|---:|---:|---|
| `head_on_long_040` (`0.40`) | **通过** | 是 | 0.0996 | **0.6500** | **455 / 455** | 18.4 / 46.0 / 86.9 | 1 | 1 | **0** | - |
| `head_on_040` (`0.40`) | **通过** | 是 | 0.0991 | **1.0716** | **843 / 843** | 17.7 / 26.6 / 63.9 | **0** | **0** | **0** | - |
| `crossing_012` (`0.12`) | **通过** | 是 | 0.0384 | **1.1015** | **694 / 694** | 11.8 / 19.7 / 35.0 | **0** | **0** | **0** | - |
| `dual_012` (`0.12`) | **通过** | 是 | 0.0693 | **1.2340** | **911 / 911** | 18.1 / 31.6 / 48.6 | **0** | **0** | **0** | - |
| `fault_prediction_expiry` (`0.12`) | **通过** | - | - | 1.4639 | 142 / 143 | 10.4 / 20.5 / 22.3 | 2 | 1(故障) | **0** | **0.2684 / 1.3365** |
| `fault_worker_timeout` (`0.12`) | **通过** | - | - | 1.4768 | 141 / 142 | 9.3 / 18.0 / 500.0 | 2 | 1(故障) | **0** | **0.1764 / 1.5530** |
| `head_on_long_025` (`0.25`, 边界) | 未通过(首步守卫) | 否 | 1.6182 | 0.4994 | 259 / 289 | 7.5 / 61.6 / 99.0 | **0** | 1 | **0** | - |

---

## 4. 轨迹图与原始证据索引

- [长直道迎面绕行 0.40 m/s](../../../../results/20_r3_b_handoff_fix_20261120/head_on_long_040/experiment/r3_scene.png)
- [短距迎面绕行 0.40 m/s](../../../../results/20_r3_b_handoff_fix_20261120/head_on_040/experiment/r3_scene.png)
- [横穿场景 0.12 m/s](../../../../results/20_r3_b_handoff_fix_20261120/crossing_012/experiment/r3_scene.png)
- [双动态障碍物 0.12 m/s](../../../../results/20_r3_b_handoff_fix_20261120/dual_012/experiment/r3_scene.png)
- [长直道低速边界 0.25 m/s](../../../../results/20_r3_b_handoff_fix_20261120/head_on_long_025/experiment/r3_scene.png)
- 原始日志与审计结果：[results/20_r3_b_handoff_fix_20261120](../../../../results/20_r3_b_handoff_fix_20261120)
