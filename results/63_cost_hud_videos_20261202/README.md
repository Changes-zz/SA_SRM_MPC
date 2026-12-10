# 阶段一：高可读性 Cost HUD 视频

全部复用 `results/62_crossing_horizon_sweep_20261202/runs/` 的原始 RViz 录屏和 `controller.jsonl`，仅做后期处理。算法、权重、控制器和主线配置均未改动。

## 推荐观看

- [compare_T2_reference_vs_T4_realtime_hud.mp4](videos/compare_T2_reference_vs_T4_realtime_hud.mp4)：2s 参考与 4s 实时配置并排；二者均 N=20。
- [compare_T2_T4_T5_boundary_hud.mp4](videos/compare_T2_T4_T5_boundary_hud.mp4)：增加 5s、N=25、dt=0.20 的边界对照。
- [T7.0_N70_hud.mp4](videos/T7.0_N70_hud.mp4)、[T9.0_N90_hud.mp4](videos/T9.0_N90_hud.mp4)：7s、9s 单片。
- [quad_T3_T5_T7_T9_hud.mp4](videos/quad_T3_T5_T7_T9_hud.mp4)：3/5/7/9s 四宫格，保留相同大小的 HUD，便于放大阅读；短片结束后保持末帧。

每个单片为 1280×1152、20fps、H.264/yuv420p；并排 2560×1152，三片 3840×1152，四宫格 2560×2304。统一以 1×仿真时间播放。

## HUD 口径

顶部固定深色面板与场景视口分开，不遮住机器人运动；原画面中的漂浮 cost 字不作为主读数。

- 显示预测时域 T、步数 N、dt、仿真时间、当前自定位速度和最新完成的 worker elapsed。超过 100 ms 时整条时间/速度/耗时行变红。
- 五列为 Goal、Control、Weighted Risk、Slack、TOTAL；第一行是原始目标值，第二行逐项除以 N。Risk 已乘 `risk.weight`，Slack 已包含松弛惩罚权重，TOTAL 为四项之和。
- 横条按 Goal / Control / Risk / Slack 的实际占比分色，并列出百分比。HUD 明确标注结果是否采纳；拒收帧也保留，不冒充正在执行的计划。数值来自最新已完成 result，速度来自最新 state；日志空缺时显示 `--`。
- `/N` 只是按预测步数归一化，不是按连续时间积分的目标，不能证明不同 dt 的问题完全等价。

## 录制速度与同步限制

2s 原片录制 RTF≈0.50，4s coarse 原片 RTF≈1.00；5s coarse 原片≈1.00，3s 原片≈0.50，5/7/9s 原片≈0.20。每个 HUD 显示其实际录制 RTF。因此并排的 2s 是慢速录制参考，不能把它的采纳率当作 RTF=1 的性能结论。真正固定 RTF=1、保留 58 时效设置的三档四场景验证见相邻目录 `63_realtime_n20_horizon_eval_20261202`。

原始录屏没有保存逐视频帧的单调时钟时间戳。这里用 `recording.json` 的实测 RTF 和录屏终点对应的 `goal_reached + post_goal_sim_seconds` 做时间缩放及终点锚定，去掉仿真开始前的空白。HUD 时间标成 `t_sim ~`；它与画面的对齐精度受视频帧周期、ROS 采样及捕获缓冲影响，不声称精确逐帧同步。所有数值本身按原始日志仿真时间索引，不插值 cost。

`manifest.json` 保存原始录屏 SHA256、缩放/偏移与输出媒体信息；`samples/` 保存每秒对应的 result 时间和五项 Raw、/N 读数；`subtitles/` 是完整 HUD 字幕。原始录屏和日志保持原样。

复现：`python3 build_videos.py`。脚本不覆盖已存在的成品；若改变排版，应先将现有成品归档到新目录。验证与预览见 `verification.json`、`preview_*.png`。

## 重复单片清理（2026-12-02）

按用户要求删除了 5 个未被 Git 跟踪、已被并排或四宫格完整覆盖的 HUD 单片（2s、3s、5s，以及 coarse 4s/5s），释放 35,430,478 字节（约 33.8 MiB）。保留 7s、9s 单片和三个组合视频，共 5 个视频；所有实验数据、图表、字幕、审计文件保留。清单及删除前哈希见 `duplicate_video_cleanup.json`。此前 10 个视频的验证记录为清理前历史记录；再次运行 `build_videos.py` 会重新生成被删除的单片。
