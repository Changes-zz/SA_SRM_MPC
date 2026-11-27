# Gazebo Classic 仿真实验包

[项目首页](../../../README.md) · [当前场景指南](../../06_场景验证/README.md) · [项目状态](../../PROJECT_STATUS.md)

`sa_srm_mpc_gazebo` 提供独立仿真插件、launch、雷达实验配置，以及 scene1 / demo_rectangular 地图资源。构建依赖 ROS 2 Humble、Gazebo Classic 11 和 `dynamic_obstacles_sim`；具体构建与启动命令见场景指南。

## 启动入口

| launch | 用途 | 默认执行状态 |
|---|---|---|
| `r1_isolated.launch.py` | 世界、Jackal、租约驱动、TF 和控制器 | `dry_run=true`、`shadow_mode=true` |
| `wall_dynamic.launch.py` | scene1 墙体 + 单/双动态、混合或真实 L 墙遮挡 | `dry_run=true`、`shadow_mode=true` |
| `wall_smoke.launch.py` | 纯静态墙体仿真 + 专用雷达配置，无运动圆柱 | `dry_run=true`、`shadow_mode=true` |
| `lidar_detection.launch.py` | 提取器、感知桥接和 tracker | 不创建车辆、不启动控制器 |
| `lidar_closed_loop.launch.py` | R1 + 雷达 + 预设动态圆柱 | `dry_run=true`、`shadow_mode=true` |
| `r3_demo.launch.py` | 真值预测闭环与 RViz 演示 | 显式传给底层 `dry_run=false`、`shadow_mode=false`，允许仿真运动 |
| `lease_dry_run.launch.py` | 租约门控干运行 | 车轮禁用 |

`r1_isolated`、`lidar_closed_loop`、`r3_demo` 支持 `world`、`spawn_x`、`spawn_y`、`spawn_yaw`。world 留空沿用原空世界，坐标默认 `(0, 0)`；地图文件安装到包 share 的 `maps/` 与 `worlds/`。`goal_x` / `goal_y` 使用世界坐标系。

`lidar_closed_loop` 的 `scene` 是圆柱运动配置（crossing / dual / mixed），不是 world 文件选择。出生位置不会平移这些运动轨迹。纯静态墙体使用 `wall_smoke.launch.py` 与 `config/lidar_walls.yaml`；原开放场景配置 `config/lidar_sim.yaml` 仍为 `segment_policy: ignore`。墙体与圆柱同时存在时使用 `wall_dynamic.launch.py` 与 `config/lidar_wall_dynamic.yaml`，详见[墙体动态指南](../../06_场景验证/墙体与动态验证.md)。

```bash
ros2 launch sa_srm_mpc_gazebo r1_isolated.launch.py --show-args
ros2 launch sa_srm_mpc_gazebo lidar_closed_loop.launch.py --show-args
```

## 插件与代码来源

`src/lease_diff_drive.cpp` 源自 `gazebo_ros_pkgs` 3.9.0 的 `gazebo_plugins/src/gazebo_ros_diff_drive.cpp`；匹配头文件位于 `include/sa_srm_mpc_gazebo/lease_diff_drive.hpp`。原 BSD 2-Clause 版权和许可声明保留在源文件中。[上游源码](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/3.9.0/gazebo_plugins)。

`sa_stamped_observations` 为受控真值实验提供带仿真时间的模型观测。启用观测模型时，launch 在所选 world 的临时副本加入插件；不会把用户选定的墙体 world 替换为空世界。

驱动消费 `/sa_srm_mpc/leased_cmd` 原子消息并报告 `/sa_srm_mpc/lease_events`。执行期限、停机和恢复行为应结合现有实现及[R1 按时间执行计划报告](../../04_实验报告与记录/01_R1执行与时序/r1_timed_r3_shadow_20261118/REPORT.md)理解。零轮目标和采样净距本身不能证明瞬时物理停止或通用无碰撞性。

早期包说明中的“编码器 zero-only、尚无运动集成”描述已经被后续代码和实验取代；历史范围可从[R1 专题索引](../../R1_INDEX.md)追溯。地图生成与 launch 接入的完成情况见[场景指南](../../06_场景验证/README.md)。
