# 四场景 Gazebo + RViz 运动录像

使用 `bash tools/view_gazebo_scene.sh <场景>` 的现有仿真入口，运动开启，仿真持续运行。Gazebo 使用已确认的固定俯视角，RViz 作为左上角浮动画面；两路图像由同一个 FFmpeg 进程实时采集。不包含其他桌面窗口。

| 场景 | 视频 |
|---|---|
| 单动态横穿 crossing | [播放](crossing/crossing_gazebo_rviz.mp4) |
| 双动态 dual | [播放](dual/dual_gazebo_rviz.mp4) |
| 动静混合 mixed | [播放](mixed/mixed_gazebo_rviz.mp4) |
| L 墙遮挡 occlusion | [播放](occlusion/occlusion_gazebo_rviz.mp4) |

每段均包含小车实际运动、障碍物和到达后的停车画面。启动窗口和设置取景期间的少量起步过程未包含在录像内。H.264，1350×1450，15 fps，无音频。每个子目录的 `recording.json` 保留到达事件、里程计首末样本和对应运行日志位置。

本次仅录制四段交互演示，不重刷 16 轮验收，也不改变封板算法或参数。

复现录制（在本机 X11 图形桌面、端口空闲时）：

```bash
cd /home/changes/Research/SA_SRM_MPC
source /opt/ros/humble/setup.bash
source /home/changes/Research/perception_ws/install/setup.bash
source runtime_ros/install/setup.bash
python3 tools/scene_video/record_scenes.py mixed crossing dual occlusion --output /tmp/sa_scene_videos
```

录制工具依赖本机 2560×1600 桌面、FFmpeg、X11/XTest 和 ROS Humble；窗口布局坐标针对本机。输出目录中已有同名视频时拒绝覆盖。

检查结果：四段均完整解码通过，画面首末车体位置发生变化，四轮均记录到 `goal_reached`。时长分别为 crossing 34.3 秒、dual 36.8 秒、mixed 34.7 秒、occlusion 17.3 秒。见 [机器检查记录](verification.json)。
