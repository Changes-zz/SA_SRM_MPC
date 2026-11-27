# Gazebo 与 IBus 异常退出提示检查

2026-11-17，按用户请求检查截图中的两个提示；没有启动 MPC 控制或运动测试。

- Gazebo 的历史 `gzclient` 报告记录于 2026-11-13，信号为 SIGABRT；当时日志显示 Camera 空指针断言，既有 R1 启动文件随后增加 Classic 资源路径和模型 mesh ASCII 路径处理。历史 `gzserver` 报告记录于 2026-11-17 10:08，亦为 SIGABRT，回溯文件截断，不能确定此次服务端中止原因。截图中弹窗出现时间不能等同于崩溃发生时间。
- 在 ROS 本机隔离域、`enable_control:=false` 下重新运行既有 R1 图形启动约 25 秒：`gzserver`、`gzclient` 启动，Jackal spawn 成功，运行期间未见 Gazebo 异常退出；[日志](../../../../results/gui_diagnosis_20261117/gui_launch.log)。测试结束由超时工具发送 SIGINT，服务端正常结束，图形端随后由 launch 发送 SIGTERM；未发现遗留 Gazebo 进程。当前工具无法读取本机原生窗口，不能据此证明图像正常显示。
- 当前用户 IBus 服务在运行，活动引擎为 `libpinyin`；单独启动 `ibus-setup` 约 8 秒，未在此期间自行退出。`/var/crash` 中可见的一份 IBus 守护进程报告属于另一系统用户，不能将其认定为截图中 IBus Preferences 的报告或根因。未重置输入法、删除报告或修改系统配置。

结果说明当前短时复测未重现两个异常，不构成永久修复证明。若再次出现，请保留当时的崩溃详细信息及发生时间；不要选择自动重启造成连续弹窗。可按 [R1 启动说明](../../../05_模块使用说明/sa_srm_mpc_ros/R1_README.md) 在隔离环境、禁用控制的情况下验证窗口。
