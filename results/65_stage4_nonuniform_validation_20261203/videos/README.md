# 4段原生RViz HUD对比视频

左侧：58控制策略、均匀2.0 s；右侧：8×0.10+12×0.20 s、3.2 s非均匀网格。每侧均为本次另外运行的真实RViz窗口录制，1920×1080原生像素；合成3840×1080、20fps，没有修改已有视频。四场景各一段，不挑选表现较好轮次。

这是8轮独立展示运行，不替代16轮正式验收，也不是58历史原始录像。首个控制请求近似对齐，实际启动/编码相位有小幅抖动，不能视作逐帧严格配对。每侧裁至到达后0.25 s；较早结束的一侧保持末帧，并标注GOAL - FRAME HELD，直到另一侧结束。

HUD是RViz原生固定面板，显示实际结果的Raw、/N、五项cost、仿真时刻、速度、worker耗时、采纳状态及占比。旧漂浮黄色cost Marker已关闭；3.2 s面板通过只读日志桥接显示准确非均匀步长，控制源码不改。

展示扩展只安装于本结果目录media_install；主线HUD插件与安装不改。初次展示启动因漏传Gazebo插件路径失败，日志完整保存于media_startup_failure；该批没有控制器结果，不属于性能重跑。另保留media_layout_preview中的画面预检素材：面板遮挡起步轨迹后主动调整布局，未依据性能结果挑选。

- [crossing](crossing_58_vs_nonuniform32_hud.mp4)
- [dual](dual_58_vs_nonuniform32_hud.mp4)
- [mixed](mixed_58_vs_nonuniform32_hud.mp4)
- [occlusion](occlusion_58_vs_nonuniform32_hud.mp4)
