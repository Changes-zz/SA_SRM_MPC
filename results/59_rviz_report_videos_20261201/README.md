# RViz 汇报视频重录（2026-12-01）

已重新录制 **4 段正式场景 + 2 段时域对照**，另提供一段左右并排对照。全部使用当前58版算法，正常扫描、固定相同场景与初始状态；本轮6/6到达且事后模型净距≥0.02m。旧录像保持原样。

## 视频入口

正式场景均为 **T=2.0s、速度上限0.28m/s**；对照仅为crossing，速度上限0.40m/s，T分别为2.0s/3.0s。两者都保持雷达过程加速度标准差0.40m/s²和全部目标/风险权重。

| 视频 | 时长/s | 到达仿真时刻/s | 最小圆柱净距/m | 最小墙净距/m | 规划接受率 |
|---|---:|---:|---:|---:|---:|
| [formal_crossing_T2.0_v0.28](videos/formal_crossing_T2.0_v0.28.mp4) | 33.45 | 27.77 | 0.399 | 1.317 | 100.00% |
| [formal_mixed_T2.0_v0.28](videos/formal_mixed_T2.0_v0.28.mp4) | 35.80 | 30.05 | 0.435 | 1.090 | 100.00% |
| [formal_dual_T2.0_v0.28](videos/formal_dual_T2.0_v0.28.mp4) | 56.50 | 50.55 | 0.370 | 1.449 | 100.00% |
| [formal_occlusion_T2.0_v0.28](videos/formal_occlusion_T2.0_v0.28.mp4) | 29.20 | 23.45 | 1.712 | 1.678 | 100.00% |
| [crossing_T2.0_v0.40](videos/crossing_T2.0_v0.40.mp4) | 31.75 | 26.04 | 0.369 | 0.435 | 99.11% |
| [crossing_T3.0_v0.40](videos/crossing_T3.0_v0.40.mp4) | 30.55 | 24.86 | 0.549 | 0.542 | 100.00% |

[左右并排播放：左2秒、右3秒](videos/crossing_T2s_vs_T3s_v0.40.mp4)。独立录像按录制起点并排，取共同长度30.55秒；没有时间缩放，不能视为逐帧严格同步的消融实验。

## 本次实录的结论边界

四个正式录像均无规划拒收。0.40m/s的2秒对照有2次拒收（见原始summary.json）；3秒对照无拒收，均安全到达。当前4段正式录像是4轮新记录，不能写成本次重新完成16轮；16/16、542项测试是[58版历史验收](../58_fragmented_lidar_geometry_20261129/README.md)的结果。

**本次3秒版本仍有向世界坐标负x侧绕行，没有复现截图所说的“3秒一定主动减速从后方穿过”。** 2秒横向范围约[-1.265,+0.017]m，3秒约[-1.158,+0.114]m；到达仿真时刻26.04s与24.86s，圆柱最小净距0.369m与0.549m。可以报告这一次更大净距、略短耗时，不能据单轮证明延长时域总能消除局部绕行。

![实际轨迹与速度对照](crossing_horizon_comparison.png)

## 文件、复现与参数

- `videos/`：推荐播放的6段完整视频、1段并排视频、6张预览以及[图例说明](videos/RViz视频与图例说明.md)。均为20fps、H.264/yuv420p；单段1280×872，并排2560×872，无音频。
- `formal/`、`comparison_20/`、`comparison_30/`：原始RViz窗口视频、控制日志、独立观察日志、评估summary.json、RViz相机配置和实际参数快照。完整录像从初始出生附近录至到达后约6秒，未剪掉等待和绕行。
- 整理版只去除RViz菜单/状态栏，并单独加参数标题，六段帧数与各自原始录像一致。`videos_manifest.json`包含校验和、分辨率、帧数、时长和参数；`recording_audit.json`汇总净距与54份受保护文件检查。
- `comparison_configs/`：独立配置副本；控制器、雷达和显示的预测步数同步20/30，dt均0.1s；源码目录通过符号链接复用当前项目，主配置未改。这些链接不构成独立源码归档。
- 视觉节点与控制器不使用Gazebo障碍真值。单独的既有评估观察器只把真值写入recording.jsonl，用于离线净距检查，不回馈控制和显示。净距使用0.3m小车圆盘、0.2m圆柱和采样插值模型，不是接触传感器证明。
- 本次只扩展录制脚本参数和显示launch的prediction_steps选项；默认20不变。任务书算法、两份主配置、预测与风险模块未改。

在ROS桌面终端中，使用全新输出目录重录：

```bash
bash /home/changes/Research/SA_SRM_MPC/results/59_rviz_report_videos_20261201/reproduce.sh /tmp/sa_report_rerecord
```

脚本自动加载ROS与两个overlay。可直接使用tools/scene_video/record_rviz_scenes.py的--mpc-root、--speed-limit、--lidar-config、--prediction-steps选项。package_videos.py与summarize.py用于本目录的整理和报告再生成；为避免覆盖，视频包装器拒绝已有同名文件。
