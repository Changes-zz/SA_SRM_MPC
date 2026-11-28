# 只读雷达感知 RViz 显示验证

2026-11-27：复用 `dynamic_obstacles_sim/static_map` 和 `ExplorationVisualizer` 的栅格/轨迹实现，新增显示适配层和纯只读 `lidar_perception_visualizer`，通过独立 `lidar_visualization.launch.py` 挂接现有仿真。

最终样式按用户后续要求与当前 Gazebo 对齐：墙体五层深绿、绿、黄、橙、红，总视觉高度 5 m；动态蓝色圆柱、静态橙色圆柱，高 1 m；圆柱位置和半径保留雷达估计。附红色中心点、速度箭头、预测线和二维 95% 协方差椭圆；静态圆柱无速度箭头。地面为淡蓝色、白色细网格，显示已行驶轨迹、雷达墙段、6 m 动态 ROI 和绿色 GOAL。控制和碰撞配置没有修改。

验证：

- 两个 ROS 包构建通过。
- ROS 回归测试 262 项通过；最终圆柱配色调整后，9 项可视化专项测试再次通过。
- 真实 `mixed` 雷达仿真联调通过，收到 196 个墙格、704 个地面格、已行驶轨迹和全部感知标记。见 [gui_smoke.json](gui_smoke.json)。
- 实际 RViz OpenGL 窗口截图见 [rviz.png](rviz.png)，最终显示进程启动及退出正常，见 [visualization.log](visualization.log)。
- 实际 ROS 节点图确认：感知可视化只订阅 scene、world_raw_obstacles、goal_pose、TF 和仿真时钟；业务输出只有 MarkerArray，无 Gazebo 真值订阅、服务调用或控制输出。

查看：

```bash
cd /home/changes/Research/SA_SRM_MPC
bash tools/view_gazebo_scene.sh mixed
```

挂接已有运行及编码器里程计的说明见[查看指南](../../docs/06_场景验证/Gazebo与RViz运动查看.md)。
