# Gazebo 崩溃提示及实验退出检查

Ubuntu `/var/crash/_usr_bin_gzserver-11.10.2.1000.crash` 的日期为 2026-11-18 13:46:24，退出信号为 SIGABRT，命令行对应本项目的 `dry_worker` 禁用车轮实验。时间与本对话中人工中断该实验吻合；不能从截图单独确定它显示的是哪一条记录，但这是当前机器上匹配的最近 Gazebo 报告。转储仅约 65 KB 且不完整，GDB 无法给出堆栈，因此不能断言 SIGABRT 的内部触发点，也不能排除其他 Gazebo 故障。

此前 R1 测试脚本正常退出时对整个实验进程组发送 SIGTERM，ROS launch 自己又向子进程发送退出信号，可能造成重复且并发的退出。现在正常结束时只向 launch 进程发送 SIGINT，等待最多 6 s，由 launch 有序关闭子进程；仍有残留时保留组 SIGKILL 兜底。安全观察出现问题时仍立即 SIGKILL 全实验组，未延长安全故障下的停止时限。修复只改变实验工具的收尾，不证明所有 SIGABRT 均由重复信号造成。

正常关闭验证第一次显示 Gazebo 已正常退出，但 `safe_mpc_controller` 和 `odom_tf` 在 rclpy 已关闭时又调用 shutdown，退出代码为 1。已让这些 ROS 节点处理 KeyboardInterrupt 并调用 `try_shutdown`；预测节点同样适用。没有更改控制算法、停车逻辑或租约期限。

最终验证：隔离域中禁用车轮的 Gazebo 运行及退出成功，`gzserver`、控制器、odom_tf 和 robot_state_publisher 均记录正常退出，`forced_cleanup=false`、无残留进程，原 crash 文件时间和大小不变；原记录未删除。详见 `results/09_gazebo_shutdown_20261118/dry_final/`。退出及观察器相关测试 25 项通过。这次只验证一轮受控的正常退出，并没有复现或解决上轮边界事件源超时；R1 和 R2 原验收结论不变。
