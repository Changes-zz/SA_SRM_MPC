# 交接指令：已完成权重调参与原生 HUD，从当前结果继续

请在 `/home/changes/Research/SA_SRM_MPC` 仓库接手工作。先完整阅读本文及下列报告，理解当前状态；本交接不要求重新启动参数搜索。后续具体实验或录制以用户追加任务为准。

## 1. 老师明确的研究方向

- 使用原 58 标准场景与参数条件，保证问题可复现；暂不改变方法本身。
- 研究目标、控制、风险、松弛四项权重的影响。不要通过更换几何、引入新的遮挡/变速机制、改为椭圆预测或扩大预测视野来代替权重验证。
- “可能是 J_goal 没发挥太大作用”是待检验的猜想，不是已证实的结论。
- 固定 T=2.0 s、N=20、均匀 dt=0.10 s、速度上限 0.28 m/s。算法公式、KF、Random Loss、σ→θ、SRM、MPC、安全护栏和控制调度保持原样；参数通过隔离配置调整。
- 视频沿用用户最新要求：只录 crossing。已有 dual/mixed/occlusion 数据用于跨场景验证，不代表授权录制其他场景。

## 2. 必读材料：调参已经完成三轮

1. `/home/changes/Research/SA_SRM_MPC/results/79_weight_tuning_r1_ofat/REPORT.md`
2. `/home/changes/Research/SA_SRM_MPC/results/80_weight_tuning_r2_combo/REPORT.md`
3. `/home/changes/Research/SA_SRM_MPC/results/81_weight_tuning_r3_cross_scene/REPORT.md`
4. 第三轮同目录 `verification.json`、`trial_metrics.csv`、`summary_by_config.csv`、`trials/` 和 `mpc_roots/`。
5. `/home/changes/Research/SA_SRM_MPC/results/79_native_rviz_hud/README.md`
6. 原场景入口：`/home/changes/Research/SA_SRM_MPC/results/58_fragmented_lidar_geometry_20261129/README.md` 和 `run_validation.py`。

不要把已经完成的单因素扫描、组合筛选和第三轮跨场景验证重新列为未完成任务。

## 3. 当前应保留的参数

实际配置位于：
`/home/changes/Research/SA_SRM_MPC/results/81_weight_tuning_r3_cross_scene/mpc_roots/<配置名>/`

| 配置 | cost.goal_weight | 控制权重倍率 | risk.weight | safety.slack_weight | 定位 |
|---|---:|---:|---:|---:|---|
| C0_base | 1.0 | 1× | 2.0 | 5000 | 原始对照 |
| C1_g3 | 3.0 | 1× | 2.0 | 5000 | 首选稳健候选，只改变一个数 |
| C5_g6_s2000 | 6.0 | 1× | 2.0 | 2000 | 效率候选，保留与 C1 的权衡 |
| C3_g10 | 10.0 | 1× | 2.0 | 5000 | 留档备选，不作为当前首推 |

控制权重均保持 `control_diagonal=[0.1,0.001]`、`change_diagonal=[0.2,0.002]`。θ_min=0、θ_max=5、σ_ref=0.5。这些均是已有配置中的实际权重，不要再次叠乘同名权重。

## 4. 已观察到的结果与边界

第三轮共 32 条：4 配置 × 4 原 58 标准场景 × nominal/impaired。

| 配置 | 安全到达 | 最差圆柱净距 m | 最差墙距 m | 平均到达 s | 平均低速 s | 平均 SLSQP 成功率 | 平均风险积分 |
|---|---:|---:|---:|---:|---:|---:|---:|
| C0_base | 7/8 | -0.050 | 0.247 | 31.388 | 2.568 | 97.1% | 5.612 |
| C1_g3 | 8/8 | 0.418 | 0.720 | 25.769 | 1.640 | 约 99.35% | 4.835 |
| C3_g10 | 8/8 | 0.385 | 0.741 | 29.690 | 1.830 | 约 99.3% | 6.159 |
| C5_g6_s2000 | 8/8 | 0.393 | 0.865 | 24.419 | 1.787 | 约 98.69% | 5.247 |

- C1 相对本轮 C0 平均快约 5.6 s，低速时间少约 36%；C5 平均快约 7.0 s，但风险积分与求解成功率略逊于 C1。保留两个候选，不宣称其中一组全面最优。
- C3 在 dual nominal 用时 66.03 s，并出现明显绕圈；不能因为 crossing 中较快就直接推荐 goal_weight=10。
- C0 本轮 crossing impaired 发生碰撞；第二轮同类条件曾安全，说明实时启动/调度仍有变异，不能假设相同种子保证逐帧相同。
- 第三轮每个配置每场景每条件只有一次。8/8 是这批样本的结果，不是普遍安全性、碰撞概率或统计显著性的证明；第二轮与第三轮 crossing 的条件有重叠，不能合并当作独立样本。
- Round 2 的 C1 有/无 SRM 对比提示本样本低速停滞减少，但并未证明净距或事后真实风险改善：有 SRM 的风险积分略高。不要将其概括为 SRM 所有指标都更优。
- 原 58 impaired：噪声 0.01 m、延迟 0.05 s；crossing/dual/mixed/occlusion 的种子分别为 4401/4501/4601/4701。第三轮 nominal seed=1。Occlusion 的安全评估包含到达后约 8 s 保持区间。

## 5. 原生 RViz HUD 已完成

- `/sa_srm_mpc/cost_hud` 仍为向后兼容 schema 1。
- 原生插件显示 T/N、步长描述、仿真时间、速度、worker ms、终端 σ/θ、SAT、代价与可选状态横幅；worker >85 ms 标红。默认右上角，不需要后期叠字。
- COASTING 来自真实新鲜 scene；只有明确上游 blackout 标记才能声称 BLACKOUT。不要伪造遮挡状态或 θ 跳升。
- `runtime_ros` 已编译；全量算法 287 项、ROS 335 项，共 622 项 pytest 通过。
- 实拍证据：`/home/changes/Research/SA_SRM_MPC/results/79_native_rviz_hud/live_refined/rviz_live_hud.png`。
- 该目录 `rviz_contract_*` 是独立显示测试夹具，不是实验指标或真实遮挡实验，不能混用。

## 6. 仓库状态与保护要求

- HEAD 仍为 `0841bbeb49f18f0a405f744d948e733063c74faf`，对应冻结基线 v2.0-paper-base。
- 有 6 个用户已授权但未提交的 HUD 改动，必须保留：
  - `sa_srm_mpc_ros/sa_srm_mpc_ros/cost_hud.py`
  - `sa_srm_mpc_ros/sa_srm_mpc_ros/node.py`
  - `sa_srm_mpc_ros/test/test_cost_hud.py`
  - `sa_srm_mpc_rviz/src/cost_hud_display.cpp`
  - `sa_srm_mpc_rviz/include/sa_srm_mpc_rviz/cost_hud_display.hpp`
  - `sa_srm_mpc_gazebo/config/lidar_scene_view.rviz`
- 不要 reset/restore 到标签而丢失 HUD。新实验前保存当前 tracked diff 与哈希，结束后要求与起点一致，而非错误地要求现有 diff 为空。
- 79/80/81 调参配置与所有历史结果均保留；不得覆盖历史日志、只保留成功重跑或直接把新参数写回主线默认配置。
- 后续新输出使用未占用的独立 results 子目录。先核对当前进程和目录，不假设只有本交接列出的结果存在。

## 7. 后续复验/录制时沿用的规则

- 先 source ROS Humble、`/home/changes/Research/perception_ws/install/setup.bash`、本仓库 `runtime_ros/install/setup.bash`；目标 RTF=1.0，同时报告稳定运行区间的实际 RTF。
- 保持原 58 canonical 场景；不要混用 73/77 的随机运动 seed01/seed05 场景清单。78 中的视频属于后者，不能冒充本批原 58 调参结果。
- 以 C0、C1、C5 为主要展示对象；C1 为主推、C5 为效率备选。任何 GUI 新实录都使用本次运行自己的指标，不沿用无 GUI 报表数字；所有碰撞、超时与启动失败均留档。
- 不以到达目标代替安全：遵循原 posthoc 的目标、终点误差、圆柱与墙体 ≥0.02 m 净距、完整轨迹/真值支持等判据。
- 原生 HUD 的求解风险代价与事后真值风险积分分开报告；二者不是同一个指标。
- 运行结束清理本次所属 Gazebo/ROS/RViz 进程，保持现有源码改动与历史结果完整。

接手后先只读核对报告、参数根目录及仓库状态，简要确认理解；不要自动重新搜索参数或扩大实验规模。随后按用户具体的下一步任务执行。
