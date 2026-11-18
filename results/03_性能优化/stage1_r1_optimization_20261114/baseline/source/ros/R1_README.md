# R1 空场景启动与当前状态

R1 尚未验收：目前原 Stage 1 求解超过安全时限，控制器会拒绝过期结果并保持零速。不要把以下仅显示环境的启动方式当作运动验收。

从项目根目录构建：

```bash
source /opt/ros/humble/setup.bash
source /home/changes/科研/algorithms_ws/install/setup.bash
colcon build --base-paths sa_srm_mpc_ros
source install/setup.bash
```

在无真实机器人、无旧仿真控制节点的隔离环境中，只启动 Gazebo、Jackal 和 TF（默认控制器关闭）：

```bash
export ROS_DOMAIN_ID=213 ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI=http://127.0.0.1:14589
ros2 launch sa_srm_mpc_ros r1_gazebo.launch.py \
  stage1_root:="$(pwd)" gui:=true enable_control:=false
```

在当前环境如 ROS 日志目录不可写，可先设置 `export ROS_LOG_DIR=/tmp/sa_mpc_r1_roslog`。启动文件自动补充 Gazebo Classic 自带 media 路径，将原 mesh 复制到临时 ASCII 路径，并设置 100 Hz `/clock`。正常结束使用前台终端 Ctrl+C；自动测试需以独立进程组管理和回收子进程。不要复用会启动旧控制器的 launch。

详细测量、截图、已知问题和试验停止记录见 [R1 报告](../results/r1_20261113/REPORT.md)。图形界面验证完成后已停止，R2 未启动。
