> 阶段说明：以下保留该适配阶段的实现与实验边界。当前使用入口见[项目首页](../../../README.md)、[项目状态](../../PROJECT_STATUS.md)和[Gazebo 操作说明](../sa_srm_mpc_gazebo/README.md)。

# R1 空场景启动与当前状态

> **2026-11-17 更新：**下文的求解性能和影子锁描述保留作为历史记录，不代表当前代码状态。最新闭环进展见 [R1 状态与时序报告](../../04_实验报告与记录/01_R1执行与时序/r1_state_timing_20261117/REPORT.md)。排查图形问题时，请使用下面的 `gui:=true enable_control:=false` 启动方式；这仅显示仿真，不启动 MPC 控制器。图形端曾因资源路径缺失崩溃，启动文件已为 Gazebo Classic 补充资源路径并处理模型文件路径。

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

详细测量、截图、已知问题和试验停止记录见 [R1 报告](../../04_实验报告与记录/01_R1执行与时序/r1_20261113/REPORT.md)。图形界面验证完成后已停止，R2 未启动。

## 2026-11-14 安全停点

Stage 1 解析梯度候选及 ROS 影子时序已完成对照验证，但首个真实运动试验触发独立计划期限报警。为防止未验收的运动代码被再次运行，控制节点当前只允许 `shadow_mode:=true`；`shadow_mode:=false` 会在启动时明确报错。不能通过修改此锁或放宽监视器继续运动，必须先独立复核时钟与控制指令跨话题观测顺序、驱动接收时刻和期限保证。

完整证据和基线见 [Stage 1 优化与 R1 报告](../../04_实验报告与记录/04_算法性能与展示/stage1_r1_optimization_20261114/REPORT.md)。原 Stage 1 求解器与本轮开始时 ROS 适配器的逐文件快照位于该目录的 `baseline/source/`。
