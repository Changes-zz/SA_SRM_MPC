> 历史快照（2026-11-24）：以下“当前”指记录当时。现有代码已增加雷达闭环入口，最新范围见[项目首页](../../../../README.md)。

# 雷达接入：独立感知阶段记录

当前状态：实验性感知链路，**尚未接入控制器，不能用于闭环行驶**。

## 上游版本与构建

源码位于 `/home/changes/科研/perception_ws/src/obstacle_detector_2`，来源为
`https://github.com/harmony-eu/obstacle_detector_2` 的 `humble-devel`，检出的提交为
`6ff7ac48d54e41c559158a4472a6df8f97eaf616`。系统已安装 Armadillo 和相关 ROS 依赖。
该版本的 `CircleObstacle` 定义包含 `uid`，但原始提取消息的 `uid` 不是跟踪 ID。

本机 ROS Humble 的接口生成器不能正确处理构建路径中的中文目录，因此用英文路径建立临时构建工作空间：

```bash
mkdir -p /tmp/sa_perception_ws/src
ln -sfn /home/changes/科研/perception_ws/src/obstacle_detector_2 /tmp/sa_perception_ws/src/obstacle_detector_2
cd /tmp/sa_perception_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select obstacle_detector
source /tmp/sa_perception_ws/install/setup.bash
```

`/tmp` 中的构建和安装文件可能在重启后被清理；源码保留在独立工作空间。

## 已实现和验证

- `lidar_detection.launch.py` 只启动提取器，输入默认为 `/jackal/velodyne/scan`；输出保留雷达坐标系和扫描时间戳。它不启动车辆和控制器。
- 实验桥接节点 `lidar_obstacle_bridge` 通过扫描时间查询 `world` TF，对原始圆心进行关联并送入 Stage 2 位置 KF，发布原子场景快照。此方式避免将上游 tracker 定时重发的时间戳误认作新扫描，也避免串联两次滤波；当前还没有使用上游 tracker 的 ID。
- 在隔离 Gazebo、`dry_run=true` 下观察到 scan 的 frame 为 `VLP_16`，`world -> VLP_16` 存在；实际扫描到碰撞圆柱，某帧拟合半径约 0.233 m（含 0.02 m 裕度）。桥接在等待扫描时间的 TF 后发布过有效场景。
- 场景中的所有圆当前统一作为带协方差的目标；不做静态分类和 Top-K 裁剪。出现不支持的线段或目标超过观测期限时场景无效。

## 未完成与限制

- 未实现控制器对场景话题的消费、动态目标集合和逐目标半径约束；未实现雷达版一键闭环启动或 RViz 轨迹显示。
- 未完成检测率、时间对齐真值误差、协方差覆盖率、遮挡和源断流的量化测试，也未完成单动态、双动态和混合场景闭环验收。
- 桥接当前为实验实现：数据关联、目标消失后的恢复、时钟回跳、消息队列溢出、TF 缺失和 ROS 时钟暂停等边界还需完整设计和测试。不得用其当前输出驱动机器人。
- 上游 tracker 不应直接用其定时重发的 header 时间刷新扫描有效期；应先验证关联语义、保持原始扫描时间并处理按扫描时间的 TF。
- 真值模式仍是现有控制器的默认模式。空目标 Stage 4 求解支持仅是求解器基础改动，并不表示控制器已支持空场景协议。
