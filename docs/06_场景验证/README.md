# scene1 与小房间场景验证

同时打开 Gazebo、RViz 并让小车运动：见[运动查看指南](Gazebo与RViz运动查看.md)，在图形终端执行 `bash tools/view_gazebo_scene.sh mixed`。

[项目首页](../../README.md) · [项目状态](../PROJECT_STATUS.md) · [Gazebo 包说明](../05_模块使用说明/sa_srm_mpc_gazebo/README.md)

已完成地图接入及纯静态低速闭环冒烟：小房间 1 轮、scene1 直行 3 轮与 90° 初始转向 3 轮均到达。[完整报告与原始记录](../04_实验报告与记录/07_墙体场景/scene1_static_smoke_20261126/REPORT.md)保留几何排查、失败试验及最终数据。2026-11-26 的[求解候选与 L 墙复验](../04_实验报告与记录/07_墙体场景/scene1_wall_completion_20261126/REPORT.md)曾出现负净距，其失败记录保留。

2026-11-29 当前开发版本的 A+B、动态松弛精确消元和雷达碎弧几何修复已完成四场景16/16安全复测、542项回归，结果与后续仍存在的局部绕行见[58报告](../../results/58_fragmented_lidar_geometry_20261129/README.md)。

继续单/双动态、动静混合和真实 L 墙遮挡，使用[墙体与动态验证指南](墙体与动态验证.md)中的独立配置与路径。

## 地图与生成来源

| 地图 | 尺寸 | 文件 | 用途 |
|---|---|---|---|
| scene1 | 30 × 30 m | [栅格](../../sa_srm_mpc_gazebo/maps/scene1.txt)、[world](../../sa_srm_mpc_gazebo/worlds/scene1.world) | 走廊、内墙、转角验证 |
| demo_rectangular | 12 × 6 m | [栅格](../../sa_srm_mpc_gazebo/maps/demo_rectangular.txt)、[world](../../sa_srm_mpc_gazebo/worlds/demo_rectangular.world) | 小场景冒烟 |

两份栅格来自 `ROS2_自主探索_源码交接包_2026-11-24/ros2_ws/src/dynamic_obstacles_sim/maps/`，使用同一源码包的 `world_generator.py` 生成。分辨率 1 m；地图中心为世界原点，文本首行为 +Y，1 表示墙。生成器将横向连续占用格合为墙段；碰撞墙高 1.5 m，彩色可视墙高 5 m。[生成清单](../../sa_srm_mpc_gazebo/worlds/generation_manifest.json)记录源脚本及输入/输出 SHA-256。

注意本机 `runtime_ros/install` 内已有的旧版生成器与该源码包版本不同。复现本次产物时显式选择下述源码目录，不要混用两个版本。

```bash
cd /home/changes/Research/SA_SRM_MPC
SA_SIM_SOURCE=/home/changes/Research/ROS2_自主探索_源码交接包_2026-11-24/ros2_ws/src/dynamic_obstacles_sim
PYTHONPATH="$SA_SIM_SOURCE:${PYTHONPATH:-}" /usr/bin/python3 -m dynamic_obstacles_sim.world_generator \
  sa_srm_mpc_gazebo/maps/scene1.txt sa_srm_mpc_gazebo/worlds/scene1.world
PYTHONPATH="$SA_SIM_SOURCE:${PYTHONPATH:-}" /usr/bin/python3 -m dynamic_obstacles_sim.world_generator \
  sa_srm_mpc_gazebo/maps/demo_rectangular.txt sa_srm_mpc_gazebo/worlds/demo_rectangular.world
```

## 构建与环境

在系统 Python 的 ROS 终端中执行。本机已有依赖时：

```bash
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
cd /home/changes/Research/SA_SRM_MPC
source runtime_ros/install/setup.bash
colcon --log-base runtime_ros/log build \
  --base-paths sa_srm_mpc_ros sa_srm_mpc_gazebo \
  --packages-select sa_srm_mpc_ros sa_srm_mpc_gazebo \
  --build-base runtime_ros/build --install-base runtime_ros/install --symlink-install
source runtime_ros/install/setup.bash
```

新机器需先安装 ROS/Gazebo 及 ROS 消息依赖，构建外部 `obstacle_detector` 和 `dynamic_obstacles_sim`。若仅缺本地仿真依赖包，在已准备依赖的环境中可运行：

```bash
SA_SIM_SOURCE=/path/to/dynamic_obstacles_sim
colcon --log-base runtime_ros/log build \
  --base-paths "$SA_SIM_SOURCE" sa_srm_mpc_ros sa_srm_mpc_gazebo \
  --packages-select dynamic_obstacles_sim sa_srm_mpc_ros sa_srm_mpc_gazebo \
  --build-base runtime_ros/build --install-base runtime_ros/install --symlink-install
```

安装后两张地图和 world 分别位于 `$(ros2 pkg prefix --share sa_srm_mpc_gazebo)/maps/`、`worlds/`，也可以直接引用仓库中的绝对路径。

## 参数与预览

`r1_isolated.launch.py` 为底层入口；`lidar_closed_loop.launch.py`、`r3_demo.launch.py` 将下列参数传给它：

| 参数 | 默认值 | 含义 |
|---|---|---|
| `world` | 空字符串 | 空值使用原 `dynamic_obstacles_empty.world`；非空指定 world 文件路径 |
| `spawn_x` / `spawn_y` | `0.0` / `0.0` | 世界坐标系出生位置，单位 m |
| `spawn_yaw` | `0.0` | 初始航向，单位 rad |
| `goal_x` / `goal_y` | 随入口而定 | 世界坐标系局部目标 |

world 路径可为绝对路径，或相对启动终端工作目录的路径；不存在的文件会在启动 Gazebo 前报错。启用 `observation_models` 时，观测插件写入所选 world 的临时副本，原墙体和源 world 文件保留。

```bash
# 接续前面的环境设置；两个终端若协同运行，应使用相同环境值
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=231
export GAZEBO_MASTER_URI=http://127.0.0.1:11451
export ROS_LOG_DIR="$PWD/runtime_ros/log/scene1_preview"
ros2 launch sa_srm_mpc_gazebo r1_isolated.launch.py \
  stage1_root:="$PWD" world:="$PWD/sa_srm_mpc_gazebo/worlds/scene1.world" \
  spawn_x:=0.0 spawn_y:=0.0 spawn_yaw:=0.0 \
  goal_x:=2.0 goal_y:=0.0 dry_run:=true shadow_mode:=true gui:=true
```

该命令用于检查世界加载与出生位置，车轮默认禁用。小房间可将 `world` 换为 `demo_rectangular.world`，从 `spawn_x:=-4.0 spawn_y:=-1.0` 开始查看。无 GUI 使用 `gui:=false`。

## 墙体专用入口与复现

新增 `wall_smoke.launch.py` 组合隔离仿真与雷达检测，不生成预设动态柱。它使用 `config/lidar_walls.yaml`：端点分裂、保留线段、`discretize_static`、1 m 间距、2.3 m ROI、容量 16。圆拟合转换被禁用，以单独验证墙体；该配置不能用于证明动态目标检测或分类能力。

### 提取器首点计数修补

本机已在 `runtime_ros/src/obstacle_detector` 建立修补副本。上游 `groupPoints()` 把首个激光点重复计数，可能让首组拟合多读入下一组的点；scene1 影子试验中首段墙体因此偏斜。补丁仅修正循环起点计数，原 BSD 许可与消息接口保留。

新机器首次准备副本时执行以下步骤；若本机副本已存在，跳过复制和打补丁，直接构建。外部上游版本为 `6ff7ac48d54e41c559158a4472a6df8f97eaf616`。

```bash
# 仅首次执行复制与打补丁；cp 目标必须尚不存在
SA_DETECTOR_SOURCE=/home/changes/Research/perception_ws/src/obstacle_detector_2
mkdir -p runtime_ros/src
python3 -c 'import shutil,sys; shutil.copytree(sys.argv[1],sys.argv[2])' \
  "$SA_DETECTOR_SOURCE" runtime_ros/src/obstacle_detector
patch -d runtime_ros/src/obstacle_detector -p1 \
  < sa_srm_mpc_ros/tools/obstacle_extractor_first_point.patch

source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source runtime_ros/install/setup.bash
colcon --log-base runtime_ros/log build \
  --base-paths runtime_ros/src/obstacle_detector --packages-select obstacle_detector \
  --allow-overriding obstacle_detector \
  --build-base runtime_ros/build --install-base runtime_ros/install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source runtime_ros/install/setup.bash
ros2 pkg prefix obstacle_detector
```

本机最后一条命令应指向本仓库 `runtime_ros/install/obstacle_detector`。运行时先 source 外部依赖，再 source 本仓库 overlay；若顺序相反可能选回旧提取器。每轮工具会记录实际 detector 前缀、二进制和库哈希及 `ldd` 输出。

### 禁用车轮检查与低速运动

```bash
# 在已 source 的 ROS 终端、仓库根目录执行；输出目录必须不存在
/usr/bin/python3 sa_srm_mpc_ros/tools/run_wall_smoke.py \
  --scene scene1 --mode shadow --seconds 20 --output results/my_scene1_shadow

# 0.2 m/s 上限的仿真运动；独立 ROS 域 231 / Gazebo 端口 11451
/usr/bin/python3 sa_srm_mpc_ros/tools/run_wall_smoke.py \
  --scene scene1 --mode motion --output results/my_scene1_motion
/usr/bin/python3 sa_srm_mpc_ros/tools/evaluate_wall_smoke.py results/my_scene1_motion
```

小房间换用 `--scene demo_rectangular`，默认起点 (-4, -1)、目标 (-1, -1)。scene1 默认起点 (0, 0)、目标 (2, 0)。`--goal 0 2` 可复现初始朝向沿 +X 时的 90° 转向；这不是 L 形墙角遮挡场景。`--spawn X Y`、`--yaw RADIANS`、`--config PATH`、`--domain`、`--port` 可显式调整实验，起终点在启动前检查地图范围与中心净距。

直接使用 launch 时可执行：

```bash
ros2 launch sa_srm_mpc_gazebo wall_smoke.launch.py stage1_root:="$PWD" \
  world:="$PWD/sa_srm_mpc_gazebo/worlds/scene1.world" \
  spawn_x:=0.0 spawn_y:=0.0 goal_x:=2.0 goal_y:=0.0
```

该 launch 默认 `dry_run=true`、`shadow_mode=true`。完整运动记录应优先使用上述工具，它会保存配置、地图、源码哈希、录制与控制 trace，并仅清理本轮创建的进程组。

## 后续墙体与动态验证

1. 当前 `lidar_sim.yaml` 仍为 `segment_policy: ignore`；新墙体 profile 与它独立。混合动态/墙体测试要准备保留圆识别的配置，并单独排查墙角被拟合为圆的问题。
2. 1 m 间距对应半径 0.5 m 的静态圆，会保守膨胀墙体；2.3 m ROI 是此次低速局部设置。ROI 外排除会保留不完整可见性标志，不能把它解读成全地图约束覆盖。
3. `lidar_closed_loop.launch.py` 的 crossing / dual / mixed 及 `r3_demo.launch.py` 会自动生成圆柱；出生位置不会平移其轨迹。先核对圆柱路径不穿墙，再测试走廊单/双动态和真实转角遮挡。
4. 目标应局部可达，避免隔墙目标要求全局绕行。保存配置、独立重复和原始数据，继续审计采纳率、求解耗时、漏障、墙角误分类及地图净距。

## 本次检查

- 三个 launch 均可通过 `--show-args` 列出参数；非零出生坐标及 `goal_y` 已核对到下游动作。
- 两个 world 的直接加载路径与观测插件临时副本均保留墙模型。
- 两个 world 通过 `gz sdf -k`，可由记录的源码生成器逐字节复现。
- `sa_srm_mpc_gazebo` 构建完成，地图和 world 已安装。
- 纯静态 Gazebo 低速冒烟已完成 7 轮，见完整报告；尚无接触传感器、动态墙角或完整物理碰撞验收。

## 真机接入准备

见[真机无驱动 dry-run 准备](真机无驱动准备.md)：实际话题、TF 与时钟映射，以及影子输出隔离。该文档是准备项，不代表已完成硬件测试。
