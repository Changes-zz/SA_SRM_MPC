# MPC 参数对比：保持任务书算法不变

本目录保存 2026-11-28 的参数实验。候选来自用户提供的图片，但图片中的成功结论不作为本项目雷达闭环的验收结果。正式 `config.yaml`、`integration_config.yaml`、任务书及算法源码保持原样；`protected_sources.json` 记录其 SHA-256，实验工具每轮核验。

## 最终对照与建议

共完成 **7 组参数、31 轮 Gazebo 雷达闭环试验**。仅建议在 **crossing** 中单独采用 0.25 m/s 对比档，仍保留原转向权重。四场景不统一替换参数：mixed 当前基线和候选均出现失败，dual 降速档退化，occlusion 降速后更慢。正式默认没有自动改写。

下表“通过”同时要求到达和原 0.02 m 间隙门槛；到达耗时从首个 MPC 请求算起，包含到达但间隙不合格的轮次，不能脱离通过数解读。

| 场景 | 档位 | 通过/轮数 | 到达中位耗时 s | 最差圆柱间隙 m | 最大横向偏移 m |
|---|---|---:|---:|---:|---:|
| crossing | 基线 0.40 | 2/3 | 30.16 | −0.074 | 1.179 |
| crossing | 0.25 | **3/3** | **24.65** | **0.431** | **0.347** |
| mixed | 基线 0.40 | 2/3 | 29.54 | −0.041 | 1.152 |
| mixed | 0.25 | 2/3 | 32.13 | −0.047 | 0.706 |
| dual | 基线 0.40 | 1/1 | 32.94 | 0.346 | 0.583 |
| dual | 0.25 | 1/3 | 49.13 | −0.104 | 1.975 |
| occlusion | 基线 0.40 | 1/1 | 14.65 | 1.595 | 0.096 |
| occlusion | 0.25 | 3/3 | 21.66 | 1.603 | 0.099 |

crossing 的降速档三轮最大求解 P95 为 89.8 ms，求解失败停车与安全保护停车均为 0；相比基线三轮共 235 次求解失败停车、19 次安全保护停车，路径偏移更小。降低最大速度之后反而更快到达，与减少绕行和停车的观测一致。三轮最近交会样本均位于障碍物当时运动方向的后方；穿过障碍所在横向走廊时障碍已接近掉头，故该时刻保留 `unclear`，不强行声称整个过程始终“绕后”。

0.25 档另做四场景各一轮扫描标准差 0.01 m、延迟 0.05 s 的补充试验，4/4 通过。其中 crossing 耗时 25.43 s、最小圆柱间隙 0.462 m，最近交会样本也在后方。**扰动组通过不能抵消无额外扰动时的失败**，也不能推断加噪声提高了安全性；这组没有同期基线配对，且每场景只有一轮。

补做的基线也在 crossing 第三轮、mixed 第二轮出现负间隙。历史 results/46 的 16/16 是另一批次记录，不能视为当前所有重复启动必然通过。本轮保留全部失败，不以单次好轨迹替代重复性验证。

轨迹叠加见 [四场景路径图](figures/four_scene_paths.png)，各档第一轮为实线，后续重复为同色淡线；这是实际里程计的二维审计图。另有 [crossing 速度与 SRM 曲线](figures/crossing_motion_risk.png)（各档第一轮）和 [终点放大图](figures/crossing_goal_detail.png)。原 RViz 录像和封板数据未覆盖。

仅调整任务书 §5.4 / §5.5 已有的 Goal Cost、角速度控制代价与角速度变化代价，以及运行时线速度上限。不增加绕后规则、参考路径、终端代价，不改 SRM、机会约束、预测模型、采样数、SLSQP、初始控制序列或安全接受条件。`dt=0.1`、`N=20`、`λ_R=2`、加速度权重 `R_a=0.1` / `D_a=0.2` 保持一致；雷达实际过程噪声仍为 `acceleration_std=0.4`。

## 档位

| 档位 | Rω | Dω | qg | 速度上限 m/s | 对比目的 |
|---|---:|---:|---:|---:|---|
| baseline | 0.001 | 0.002 | 1.0 | 0.40 | 同一版本基线 |
| turn_mid | 0.05 | 0.05 | 1.0 | 0.40 | 较温和的转向惩罚 |
| turn_a | 0.5 | 0.5 | 1.0 | 0.40 | 图片档位 A |
| turn_b | 1.0 | 1.0 | 1.0 | 0.40 | 图片档位 B |
| turn_a_goal06 | 0.5 | 0.5 | 0.6 | 0.40 | 相对 A 只降低目标权重 |
| speed025 | 0.001 | 0.002 | 1.0 | 0.25 | 相对基线只降低速度上限 |
| speed060 | 0.001 | 0.002 | 1.0 | 0.60 | 相对基线只提高速度上限 |

各档 `profiles/<档位>/config.yaml` 是独立配置；`integration_config.yaml` 与正式文件逐字相同，算法目录链接到同一份受保护源码。`cost` 必须放在 `config.yaml` 中；写入 `integration_config.yaml` 不会被当前加载器采用。

## 首轮筛选发现

- `turn_a`：crossing 横向最大偏移从基线约 1.168 m 减到 0.967 m，但 mixed 圆柱最小模型间隙为 −0.042 m，不通过。
- `turn_b`：crossing 横向范围约 −0.575～+0.381 m，间隙 0.415 m，采纳率 100%；但在终点约 0.12 m 外停滞，90 s 壁钟超时。mixed 同样超时。较平滑、风险较低的局部运动并不自动满足完整到达任务。
- `turn_a_goal06`：crossing 仍在终点容差外停滞并超时，不能依靠降低目标权重直接解决。
- `turn_mid`：crossing 偏移约 0.846 m、耗时 29.51 s；求解失败停车 86 次，高于本轮基线首轮的 68 次。仅作为温和转向惩罚的对比，不做全场景推荐。
- `speed060`：crossing 耗时 27.44 s，最小圆柱间隙约 0.094 m、求解失败停车 115 次。真实雷达闭环没有复现图片中高速度下快速通过的结论。
- `speed025`：crossing 三轮均通过、最小圆柱间隙 0.431～0.462 m，求解失败停车均为 0；但 mixed 第三轮间隙 −0.047 m，dual 首轮 −0.104 m。因此不能作为四场景统一替换参数。

这里修改的是同一目标函数中已存在的权重和执行速度上限，得到不同的局部闭环行为；没有增加“强制从后方通过”的算法规则。周期障碍会掉头，局部避障还受到分类、估计和消息时序影响。图片中的理想化数值不能替代当前 Gazebo + 雷达链路的完整复测。

## 如何解释参数效果

把 `Rω` 从 0.001 提到 0.5 / 1.0，分别是提高 500 / 1000 倍；`Dω` 也提高到原来的 250 / 500 倍。转向更贵之后，减少侧偏的同时可能削弱近距离修正。接近终点时位置误差收益已经很小，在有限 2 s 时域里，大转向代价可以使停车成为更便宜的局部方案；这与 B 档采纳率 100% 但停在终点容差外的现象一致。仅凭记录不能把所有停滞定因到某一项代价。

`goal_weight=0.6` 同时改变目标项相对于风险项、松弛项和所有控制项的比例，并不是只打开“减速让行”。`speed_limit` 则改变交会相位和可执行运动，还会间接改变雷达观察视角、分类及估计链路。因此，单帧规划或某个理想化离线交会的结果，不能保证整个真实雷达闭环同样改善。

## 数据与判据

[完整逐轮表格](comparison_table.md) · [CSV](comparison.csv) · [JSON](comparison.json)。`trials/` 为无额外扫描扰动，`impaired/` 为扫描位置标准差 0.01 m、延迟 0.05 s 的补充验证。失败试验完整保留；不把“到达”单独算作通过。

- 沿用原评测器：到达原位置/速度容差，圆柱与墙体的模型表面最小间隙均 ≥ 0.02 m。负间隙表示审计采用的机器人半径 0.3 m 圆盘与障碍模型重叠，并非已获得 Gazebo 接触传感器证明。
- 到达时间 `arrival_s` 从第一次 MPC 请求算起；`goal_stamp_s` 是含启动阶段的绝对仿真时间，两者不可混比。超时保留为空，不用超时长度代替到达时间。
- `aggregate.json` 的到达时间中位数统计所有已到达轮次，其中可能包含间隙不合格的轮次；必须同时检查 `passed/n` 和最差间隙。不会把这些轮次统计成成功验收。
- `min_x / max_x` 是 world 坐标下的横向范围；朝 +Y 行驶时负 X 为左，正 X 为右。
- `passing_side` 在第一次向上穿过动态圆柱所在横向走廊时，按小车相对圆柱的位置与圆柱**当时速度**的内积判定。`behind` 表示内积为负，`ahead` 为正，圆柱接近掉头或相对位置过小时为 `unclear`。周期障碍会掉头，因此不能把“左侧”等同于“前方”。该指标不覆盖整段避障的每一个瞬间。
- `encounter_side` 补充记录与 `r3_a` 最近接近的里程计样本处的前/后位置关系，也沿用低速度/近横向对齐时不强行分类的规则。两种时刻不同，标签可能不同；判断整条绕行路线还要结合轨迹图与时序。
- 求解失败/安全停车统计使用独立 `solver_failure_stop` / `safety_guard_stop` 事件，非显示帧数。风险峰值是每次计划的预测 SRM 求和，不是碰撞概率或累积实际风险；不同闭环状态下的峰值也不等同于同一优化问题的成本比较。
- 采纳率是通过现有计划接受检查的比例，并不代表 SLSQP 全部收敛。`accepted_budget_candidates` 单列达到计算预算后仍被原接受规则采纳的候选数，不把这些候选伪装成已收敛结果。
- 间隙、绕行侧采用已结束试验的带源时间戳真值做离线审计；控制器与在线圆柱显示仍只使用雷达感知。地图、场景轨迹和评测阈值不变。
- 同一配置的实时闭环会受调度、消息到达和障碍启动相位影响，需要看重复试验，不能把单次改善宣传为必然效果。此参数研究不覆盖原封板证据，也不构成实车验收。

每轮目录保留 `trial.json`、实际 `mpc_config.yaml` / `mpc_integration_config.yaml`、`source_sha256.json`、`recording.jsonl`、`controller.jsonl`、原评测 `summary.json` 和补充 `behavior_metrics.json`。控制器启动日志中的配置 SHA-256 可与档位文件核对。

## 检查与离线回归

根目录完整单元回归 **229 passed**，记录于 [pytest.log](pytest.log)。配置、任务书及算法源码哈希与实验前逐项一致，见 [protected_sources_verified.json](protected_sources_verified.json)。另做一次 Gazebo + RViz 短冒烟，确认独立配置和 0.25 m/s 上限实际传入控制器；默认端口/域被临时占用时自动切换到 11474 / 229，旧端点保留。测试进程已清理，见 [viewer_smoke.json](viewer_smoke.json)。该短冒烟不计入 31 轮参数对比。

对五组权重各运行 8 个 Stage 1 起步/目标用例和 2 个集成离线场景，共 50 个用例。沿用原配置速度范围 0～1 m/s 和原 400/250 步上限；ROS 的 0.25/0.60 限速效果由 Gazebo 试验验证，此离线表不作为限速后的证明。

| 权重档位 | 到达/10 | 未到达说明 |
|---|---:|---|
| baseline | 10/10 | 全部到达 |
| turn_mid | 9/10 | `near_goal_moving` 达到原最大步数仍未到达 |
| turn_a | 6/10 | 3 个初速度边界异常，`moving_ahead` 达到原最大步数 |
| turn_b | 5/10 | 1 个初速度边界异常，其余失败用例达到原最大步数 |
| turn_a_goal06 | 5/10 | 2 个初速度相关异常，其余失败用例达到原最大步数 |

异常原文（`initial speed outside bounds` / `invalid initial speed`）与完整结果保留在 [offline/](offline/)，没有为候选修改算法边界处理。单元回归通过与这些候选闭环失败分别报告，不能混为“所有实验通过”。

## 复现

```bash
cd /home/changes/Research/SA_SRM_MPC
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source runtime_ros/install/setup.bash
# 新目录重新准备全部档位；不覆盖已有证据
python3 tools/compare_mpc_parameters.py prepare --output /tmp/sa_parameter_compare_new
python3 tools/compare_mpc_parameters.py offline --output /tmp/sa_parameter_compare_new
python3 tools/compare_mpc_parameters.py run --output /tmp/sa_parameter_compare_new \
  --profiles baseline turn_mid turn_a turn_b --scenarios crossing mixed --repetitions 1
python3 tools/compare_mpc_parameters.py report --output /tmp/sa_parameter_compare_new
python3 tools/compare_mpc_parameters.py plot --output /tmp/sa_parameter_compare_new
```

`run` 会复用原 `run_wall_dynamic_suite.py`，顺序启动独立 Gazebo 世界，并自动选择空闲 ROS 域与端口。`--repetitions 3` 可补齐到每场景三轮；已有完成记录通过源码/配置哈希校验后才跳过。使用 `--impaired` 写入独立扰动目录。不要同时做占用 CPU 的离线仿真和实时 Gazebo 对比。

在原 Gazebo + RViz 查看入口中选择独立参数根目录，无需重编译。下面用于 crossing 对比演示；该速度档在 mixed/dual 有已记录的失败，不适合作为统一默认：

```bash
SA_VIEW_MPC_ROOT="$PWD/results/52_parameter_comparison_20261128/profiles/speed025" \
SA_VIEW_SPEED_LIMIT=0.25 bash tools/view_gazebo_scene.sh crossing
```

未设置这两个环境变量时仍使用正式基线。A/B 档是诊断候选，存在已记录的失败，不能直接作为推荐配置。
