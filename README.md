# SA-SRM-MPC

**2026-11-29 A+B 完整复测：** 已实现首步逃逸死区修复、近终点初值竞争和预测时效预算；验证中增加动态松弛精确消元，并修复雷达小圆与短弦重复建模。四场景12轮正常+4轮加噪延迟，16/16安全到达；最小圆柱模型净距0.407m、最小墙距0.578m、各轮P95最大56.0ms，计划采纳率100%，无拒收。542项回归通过。任务书目标、预测/SRM公式、两份主配置与2秒预测时域未改；近终点绕行仍非全部消除，未实施方案C。完整对照、失败版本、源码快照和复现见[最终报告](results/58_fragmented_lidar_geometry_20261129/README.md)。

基于不确定性预测和谱风险度量的移动机器人局部避障研究项目。核心流程是位置观测 → Kalman 预测 → 自适应谱风险 → 带约束 MPC；提供离线仿真、ROS 2 Humble 适配和 Gazebo Classic 实验环境。

**历史封板状态（2026-11-27）：scene1 墙体动态按该批次硬门槛完成仿真封板。** 已恢复 results/43 的全时域动态余量，加入新生轨迹两帧确认，确认前缺测不再进入 coasting/lost。ftol、预算和变量结构保持不变。2026-11-28 新增参数复测的失败记录见下文。

同版本 12 轮无噪声 + 4 轮轻扰动，16/16 到达；最小净距估计 0.097 m，各轮 P95 最大 108.8 ms，匹配 NEES95 覆盖最低 100.0%，容量遗漏 0。选定 4 点拟合，固定视角重复遮挡最大 active 捕获延迟 0.4 s；468 项回归通过。采纳率按停车等待与运动期分别报告，作为诊断项；仍有未匹配动态与拆圆样本，完整保留在报告中。见[最新报告](docs/04_实验报告与记录/07_墙体场景/scene1_wall_seal_20261127/REPORT.md)和[运行指南](docs/06_场景验证/墙体与动态验证.md)。

**2026-11-28 参数复测补充：** 新增重复试验中，未修改参数的 crossing、mixed 基线各有 1/3 轮出现负模型间隙；高转向权重及统一降速候选也有失败。上述 16/16 属于历史批次，不能代替本轮重复性结果。当前不统一替换正式参数；crossing 单独降至 0.25 m/s 有改善，完整通过/失败记录见[参数对比报告](results/52_parameter_comparison_20261128/README.md)。

**2026-11-29 全量静态约束改写：** 在线雷达模式采用静态松弛解析消元和保守 KS 聚合，全量输入静态圆参与优化，取消固定 Top-K 思路；保留全量连续线段安全检查和求解前安全候选。验证中修复了移动圆柱短弦被放大为半径 0.5 m 静态圆的问题。沿用当前 0.28 m/s，四场景 12 轮正常 + 4 轮加噪延迟均安全到达，最小圆柱净距 0.214 m、最小墙距 0.508 m、各轮 P95 最大 90.2 ms。加噪 dual 仍有求解失败停车，部分 dual 绕行耗时较长；有限样本结论与完整失败记录见[方案 1 验证报告](results/54_condensed_static_20261129/README.md)。两份主配置及 Stage 1、预测、风险公式文件未改。

`lidar_real.yaml` 已同步本轮算法参数，保留真机输入映射；实际话题、TF、时钟、外参和噪声仍需标定。尚未执行真实硬件 dry-run，见[无驱动接入准备](docs/06_场景验证/真机无驱动准备.md)。

新增真机部署外壳：`real_dryrun.launch.py`、`lidar_real.launch.py` 和 `lease_to_cmd_vel`，支持 `fixed_frame=odom`、`child` 速度和标准 `cmd_vel` 租约转发，默认无驱动。原仿真封板版本为 `v1.0-gazebo-seal`（`9c90c95`）；本轮仅做接口冒烟与算力检查，不重刷 16 轮，也不改变已封板优化器参数。操作方法见[真机接入说明](docs/06_场景验证/真机无驱动准备.md)，471 项回归与壁钟租约、绑核检查通过；类真机 mixed 因编码器漂移与负净距估计未通过，默认保持无驱动。结果见[部署适配报告](docs/04_实验报告与记录/08_真机适配/real_deployment_20261127/REPORT.md)。 实车运动接入须使用经验证的激光/融合定位，本项目不接受未经纠偏的纯轮编码器积分作为唯一定位源；真机仍等待硬件禁驱动 dry-run；后续 Gazebo 复测见上文各日期报告。

## 从哪里开始

| 需求 | 入口 |
|---|---|
| 查看已有能力、实验结论和待办 | [项目状态](docs/PROJECT_STATUS.md) |
| 启动 scene1 / 小房间地图 | [场景验证指南](docs/06_场景验证/README.md) |
| 打开 Gazebo + RViz，并让小车运动 | [运动查看指南](docs/06_场景验证/Gazebo与RViz运动查看.md)：`bash tools/view_gazebo_scene.sh mixed` |
| 查看四场景 RViz 录像、颜色和标记含义 | [录像与画面图例](results/50_rviz_videos_20261127/videos/RViz画面图例与含义说明.md) |
| 对比转向权重、目标权重和速度上限 | [独立参数实验](results/52_parameter_comparison_20261128/README.md)，保持任务书算法与正式基线不变 |
| 墙体 + 动态圆柱、真实 L 墙遮挡 | [动态场景指南](docs/06_场景验证/墙体与动态验证.md) |
| 查找任务书、模块说明和历史报告 | [文档总目录](docs/README.md) |
| 复现完整离线算法 | [Stage 4–5 说明](docs/02_阶段说明与报告/STAGE45_README.md) |
| 查 ROS / Gazebo 启动参数 | [Gazebo 包说明](docs/05_模块使用说明/sa_srm_mpc_gazebo/README.md) |
| 查日志、轨迹和实验数据 | [结果目录说明](docs/结果目录说明.md) |

## 实现范围与验证边界

- `mpc/`：目标导航、运动学、输入/速度约束、Warm Start 和失败回退。
- `prediction/`、`risk/`：位置 KF、未来联合 Gaussian、Monte Carlo 损失、随不确定性变化的谱风险。
- `integration/`：预测、风险和优化闭环，动态障碍约束、静态圆约束及求解诊断。
- `sa_srm_mpc_ros/`：里程计适配、异步求解、计划复核、雷达场景桥接、静动态分类与 ROS 可视化。
- `sa_srm_mpc_gazebo/`：租约驱动插件、隔离 launch、雷达实验配置和栅格地图 world。

Stage 1–5 已有实现与历史验收材料；ROS/Gazebo 和雷达链路已继续开展单动态、双动态及混合实验。[2026-11-26 雷达复测](docs/04_实验报告与记录/06_雷达接入/40_static_margin_goal_seed_20261126/REPORT.md)记录三类场景共 9/9 到达，但部分采纳率和全录制区间感知有效率仍未满足既定封板条件。该结果来自原有圆柱场景，不能作为 scene1 墙体场景的验收结论。

本项目使用局部目标控制，目前没有接入供该控制器使用的全局路径规划；测试目标应放在局部可达的连通区域。仿真净距、求解耗时和到达结果均应连同对应报告的测量范围一起解读。

## 离线快速运行

Python 3.10 或以上。在仓库根目录执行；下面的虚拟环境用于离线算法，ROS 命令另用匹配 Humble 的系统 Python 环境。

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt

# 基础目标导航
python3 main.py --animate

# 完整预测 + 风险 + MPC；只运行 crossing
python3 integrated_main.py --scene crossing --animate
```

默认输出到 `results/` 下带时间戳的新目录；两个入口均拒绝覆盖非空实验目录。完整集成运行可去掉 `--scene crossing`。独立模块入口为 `prediction_main.py`、`risk_main.py`。

| 入口/配置 | 用途 |
|---|---|
| `main.py` / `config.yaml` | Stage 1 基础 MPC |
| `prediction_main.py` / `prediction_config.yaml` | Stage 2 预测 |
| `risk_main.py` / `risk_config.yaml` | Stage 3 风险计算 |
| `integrated_main.py` / `integration_config.yaml` | Stage 4 集成闭环 |
| `stage5_validate.py` / `stage5_config.yaml` | Stage 5 重复性与性能验证 |
| `final_validate.py` / `final_validation_config.yaml` | 历史归档核验与机制对照 |

Stage 5 和最终审计依赖既有 gate、测试记录及冻结源码清单；按[阶段说明](docs/02_阶段说明与报告/STAGE45_README.md)准备输入，不能仅用程序启动成功代替验收。

## ROS 2 / Gazebo 快速入口

依赖 ROS 2 Humble、Gazebo Classic 11、`gazebo_ros`、外部 `dynamic_obstacles_sim`；雷达链路还需要 `obstacle_detector`。依赖不包含在本仓库中。

本机已有运行工作空间时，在新的终端执行：

```bash
cd /home/changes/Research/SA_SRM_MPC
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source runtime_ros/install/setup.bash

# 修改包资源或 launch 后重建
colcon --log-base runtime_ros/log build \
  --base-paths sa_srm_mpc_ros sa_srm_mpc_gazebo sa_srm_mpc_rviz \
  --packages-select sa_srm_mpc_ros sa_srm_mpc_gazebo sa_srm_mpc_rviz \
  --build-base runtime_ros/build --install-base runtime_ros/install --symlink-install
source runtime_ros/install/setup.bash

# 查看 scene1：默认禁用车轮并启用影子控制
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=231
export GAZEBO_MASTER_URI=http://127.0.0.1:11451
export ROS_LOG_DIR="$PWD/runtime_ros/log/scene1_preview"
ros2 launch sa_srm_mpc_gazebo r1_isolated.launch.py \
  stage1_root:="$PWD" world:="$PWD/sa_srm_mpc_gazebo/worlds/scene1.world" \
  spawn_x:=0.0 spawn_y:=0.0 gui:=true
```

无图形环境使用 `gui:=false`。首次构建依赖、重新生成 world、雷达启动及参数表见[场景验证指南](docs/06_场景验证/README.md)。`lidar_closed_loop.launch.py` 和 `r3_demo.launch.py` 也可传入 `world`、`spawn_x`、`spawn_y`、`spawn_yaw`；切换地图后须重新核对其预设障碍轨迹。

墙体专用启动和自动记录入口：

```bash
/usr/bin/python3 sa_srm_mpc_ros/tools/run_wall_smoke.py \
  --scene scene1 --mode shadow --seconds 20 --output results/my_scene1_shadow
```

需要先加载提取器修补 overlay；[场景指南](docs/06_场景验证/README.md)包含构建方法、运动及审计命令。[本轮报告](docs/04_实验报告与记录/07_墙体场景/scene1_static_smoke_20261126/REPORT.md)保存全部探索和最终结果。墙体 profile 禁用圆转换，仅用于纯静态测试。

墙体与动态圆柱使用独立的 `lidar_wall_dynamic.yaml` 及 `wall_dynamic.launch.py`，包含分离的动态/静态 ROI、原始点圆拟合与真实 L 墙路径。完整构建、运行和审计命令见[动态场景指南](docs/06_场景验证/墙体与动态验证.md)。

## 检查与结果

```bash
# 离线算法回归
python3 -m pytest -q tests

# ROS 适配与感知测试：在已 source 的 ROS 环境中执行
PYTHONPATH="$PWD/sa_srm_mpc_ros:$PWD:${PYTHONPATH:-}" \
  /usr/bin/python3 -m pytest -q sa_srm_mpc_ros/test

# 检查 world 的 SDF 格式
gz sdf -k sa_srm_mpc_gazebo/worlds/scene1.world
gz sdf -k sa_srm_mpc_gazebo/worlds/demo_rectangular.world
```

离线结果通常包含 `summary.json`、逐周期记录、轨迹数组和图表；ROS 实验可用 `trace_path` 指定控制器 JSONL。感知录制、评估与批次汇总工具位于 `sa_srm_mpc_ros/tools/`。正式比较应保存实际配置、随机种子、原始记录和统计口径，使用新输出目录。

## 仓库布局与维护

```text
SA_SRM_MPC/
├── mpc/ environment/ visualization/  基础控制与离线仿真
├── prediction/ risk/ integration/    预测、谱风险和集成求解
├── final_validation/                审计与对照工具
├── sa_srm_mpc_ros/                  ROS 节点、测试与实验工具
├── sa_srm_mpc_gazebo/               插件、launch、config、maps、worlds
├── tests/ tools/                    算法回归与验证脚本
├── docs/                           使用说明、阶段报告和实验索引
├── results/                        原始实验数据与历史快照
└── runtime_ros/                     本机 build/install/log，Git 忽略
```

文档按“当前操作 → 阶段说明 → 按主题归档的实验报告”查阅。新报告统一放进 `docs/04_实验报告与记录/<主题>/<实验名>/`，数据放进 `results/<实验名>/`，并在报告中链接原始数据。历史报告保留当时的结论，不用旧文档中的“当前状态”覆盖较新的证据。Stage 1 原始首页已保存在[历史使用说明](docs/02_阶段说明与报告/STAGE1_README.md)。
