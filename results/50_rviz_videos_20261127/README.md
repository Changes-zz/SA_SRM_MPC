# 四场景 RViz 录像

2026-11-27，录制当前五层彩色墙体、淡蓝地面、雷达圆柱/速度/预测/不确定性、6 m 感知圈、已行驶轨迹及 GOAL。每段从小车生成后开始，持续到到达终点后至少 6 秒，仅捕获本轮 RViz 窗口。

四段视频集中保存在 [`videos/`](videos/)；画面各项含义、速度来源、红圈和颜色切换规则见同目录的 **[RViz画面图例与含义说明.md](videos/RViz画面图例与含义说明.md)**。

| 场景 | 视频 | 时长 | 画面检查 |
|---|---|---:|---|
| crossing：单动态障碍 | [crossing_rviz.mp4](videos/crossing_rviz.mp4) | 39.65 秒 | [分时刻预览](crossing/preview.png) |
| mixed：动态与静态障碍 | [mixed_rviz.mp4](videos/mixed_rviz.mp4) | 30.15 秒 | [分时刻预览](mixed/preview.png) |
| dual：双动态障碍 | [dual_rviz.mp4](videos/dual_rviz.mp4) | 43.35 秒 | [分时刻预览](dual/preview.png) |
| occlusion：L 墙遮挡场景 | [occlusion_rviz.mp4](videos/occlusion_rviz.mp4) | 24.95 秒 | [分时刻预览](occlusion/preview.png) |

视频均为 H.264 MP4，1280×960、20 fps；四个文件均通过完整解码检查，并检查了多个时刻的画面。每轮均记录到 `goal_reached`。参见 [verification.json](verification.json) 及各场景 `recording.json`。

目录结构：`videos/` 存放四段 MP4 和画面说明；`crossing/`、`mixed/`、`dual/`、`occlusion/` 保留各轮日志、录制配置、预览及元数据。原场景目录中的 MP4 路径保留为兼容链接，先前聊天中的视频仍可打开。

雷达圆柱位置、半径、速度、分类和协方差来自感知输出。录制器仅额外读取车体自身里程计与雷达 scene，用于记录运动与感知概要，没有订阅 Gazebo 障碍物真值。未改变仿真、感知和控制参数；录制配置只调整 RViz 视角与窗口布局。

红色预测线表示根据当前状态推算的未来中心路径；红色椭圆表示当前及未来各采样时刻的位置 95% 不确定性范围。显示速度由连续多帧雷达位置经卡尔曼滤波估计，并输入规划算法。

复现（先按根 README 构建并加载 ROS overlay；新的输出目录须不含同名视频）：

```bash
cd /home/changes/Research/SA_SRM_MPC
source /opt/ros/humble/setup.bash
source runtime_ros/install/setup.bash
python3 tools/scene_video/record_rviz_scenes.py crossing mixed dual occlusion \
  --output /tmp/sa_rviz_recordings
```

默认使用隔离 ROS 域 229、Gazebo 端口 11475。录制器会拒绝占用端口或已有同名视频，并在结束后清理自身启动的进程。
