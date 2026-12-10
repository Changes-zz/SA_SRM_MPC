# 导师 PPT：crossing 实时 RViz 对比视频

本目录全部素材来自 2026-12-08 本次带 GUI、串行运行的真实 RViz 主窗口采集。冻结基线 `v2.0-paper-base` / `0841bbeb49f18f0a405f744d948e733063c74faf`；未修改任何已跟踪文件或算法公式。未使用旧无 GUI 数字替代本次指标，也未重录筛选成功结果。GUI 实时启动与调度存在差异，同种子不保证逐帧一致；本素材用于展示实际运行，不代替多轮统计实验。

## 成品

| 视频 | 分辨率 | 时长 |
|---|---:|---:|
| [blackout_compare_adaptive_vs_theta0_vs_nosrm.mp4](videos/blackout_compare_adaptive_vs_theta0_vs_nosrm.mp4) | 3840×1080 | 47.90 s |
| [blackout_side_adaptive_vs_theta0.mp4](videos/blackout_side_adaptive_vs_theta0.mp4) | 3840×1080 | 47.90 s |
| [horizon_quad_T2_T3_T3.2_T4.mp4](videos/horizon_quad_T2_T3_T3.2_T4.mp4) | 3840×2160 | 46.90 s |
| [horizon_side_T2_vs_T4.mp4](videos/horizon_side_T2_vs_T4.mp4) | 3840×1080 | 43.30 s |

四宫格顺序：左上 T2、右上 T3、左下 T3.2、右下 T4。三屏顺序：adaptive、theta0、no_srm。双屏分别为 T2/T4 与 adaptive/theta0。建议 PPT 优先使用双屏版，四宫格/三屏用于总览。

## 本次 GUI 实录指标

| crossing 种子 / 方法 | 结果 | 到达耗时 s | min_gap m | Worker P95 ms | 实测 RTF |
|---|---|---:|---:|---:|---:|
| crossing_seed01_impaired_T2.0_u010 | SAFE | 41.266 | +0.0411 | 79.80 | 0.99532 |
| crossing_seed01_impaired_T3.0_nu | SAFE | 38.048 | +0.3662 | 79.89 | 0.99811 |
| crossing_seed01_impaired_T3.2_nu | COLLISION | 44.897 | -0.0210 | 80.72 | 0.99771 |
| crossing_seed01_impaired_T4.0_nu | SAFE | 33.737 | +0.6089 | 80.57 | 0.99521 |
| crossing_seed05_impaired_adaptive | COLLISION | 36.657 | -0.0851 | 80.78 | 0.99477 |
| crossing_seed05_impaired_theta0 | SAFE | 45.883 | +0.1854 | 80.76 | 0.99616 |
| crossing_seed05_impaired_no_srm | SAFE | 24.945 | +0.6247 | 72.08 | 0.99701 |

**本次 T3.2 与 adaptive 遮挡组发生碰撞，已在视频最终条标红；到达不等于安全到达。** 其余五条满足原 posthoc 的安全到达判据。`min_gap = min(动态圆柱净距, 墙体净距)`；负值表示几何碰撞。以上均为本次单次实录的结果，不能据此推断总体性能优劣。所有首选 seed01/seed05 实录完整保留，未补录 seed00，也未增加其他场景。

## 运行与时间对齐

- 每次依次 source ROS Humble、`/home/changes/Research/perception_ws/install/setup.bash`、本仓库 `runtime_ros/install/setup.bash`，见 `env.sh`。Gazebo 目标 RTF 固定 1.0；每条都是 impaired：高斯扫描噪声 0.01 m、仿真延迟 0.05 s，使用冻结 manifest 的相同组内种子。Gazebo 无 gzclient，RViz 为真实可见 GUI；不是离线轨迹重绘。
- 预测组配置和源码来自 73：N=20；T2 为 20×0.1，T3 为 10×0.1+10×0.2，T3.2 为 8×0.1+12×0.2，T4 为 3×0.1+14×0.2+3×0.3；CV 协方差预测保持精确 0.10 s 子步。源码/配置只是隔离复制，未改公式与相对权重。
- 遮挡组配置和源码来自 77 Part 2；adaptive/theta0 保持 λ_R=2.0，no_srm 按该消融定义为 λ_R=0。沿用近距触发：首扫后至少 4 s，前方 ±45° 至少 3 点位于 1.2–2.6 m，触发后在 0.35 s 源扫描时间窗内将 ±55° 扇区置为无穷；不是整台激光雷达关闭。10 Hz 扫描导致 active=0 的首个未遮挡扫描约在触发后 0.40 s。
- `t_sim=0` 为各条本次首个控制 request；按独立 `/clock`→monotonic 与每个原生 RViz 帧的 monotonic 时间戳重采样，20 fps，严格按 1× 仿真时间播放。每组触发相对首请求的时刻略有差异，不另作事件强行对齐。先到达的画面在其到达时刻定格，并保持本条真实最终结果；最长条结束后保留约 2 s 结果条。
- 实测 RTF 使用首个 request 至 goal 的 ROS 时差 / monotonic 时差，排除启动阶段。本机实测接近 1.0，并未伪造为精确 1.000。原 posthoc 的原始 RTF 字段仍保留在日志中，其包含启动时的零时钟样本，会产生偏高值，不能替代稳定运行区间 RTF。
- HUD 的 v 来自本次 state；worker、Goal/Risk/Slack、σ_end、θ_end 来自最近完成的本次 result（包括被安全护栏拒收的候选解），Risk 为原日志加权风险代价。端点取完整预测数组的末项，多个目标时显示最大值；没有有效动态预测时 σ 显示 `--`；固定 theta0 的 θ 字段始终显示其配置常数 0，其余方法无端点时显示 `--`。worker >85 ms 标红，θ=5 标 SAT。BLACKOUT 按原触发源扫描时间窗，COASTING 按真实 scene 状态及 0.05 s 扫描延迟显示；未人为延长高亮、慢放或制作假跳升。
- 原生采集帧与目标仿真时刻的最大匹配误差：25.1 ms；这是采集时间匹配误差，不含 RViz 自身显示管线延迟。详见每条 `simulation_frame_map.json` / `capture_frames.jsonl`。

## 遮挡响应与关键帧

本次 adaptive：遮挡前沿后 σ_end/θ_end 从 0.324 m / 3.24 上升至 0.400 m / 4.00，重捕获后回落至 0.330 m / 3.30。theta0 的有效预测 θ 始终为 0。该瞬时响应并不意味着整条轨迹没有碰撞。

每个成品均有 `previews/<视频名>_start.png`、`_event.png`、`_end.png`。另有遮挡各方法的独立事件关键帧；PNG 为实际成品帧，便于停下来查看短时跳升。

| 方法 | 遮挡触发 t_sim s | 原始 scan stamp s |
|---|---:|---:|
| adaptive | 0.161 | 4.142 |
| theta0 | 0.337 | 4.187 |
| no_srm | 0.822 | 4.199 |

## 留档与验收

- `runs/<trial_id>/native_rviz.mp4`：原生 GUI 录像；同目录完整保存 controller、原始感知/真值、独立 clock、逐帧采集时间、命令、配置、summary、posthoc 与 HUD 数据。`setup_attempt_01_capture_format` / `setup_attempt_02_splash_window` 为尚未启动仿真的录制初始化排障，均保留日志，不计作实验运行。
- `panels/`：单屏 HUD 成品与三屏专用大字版。`recording_manifest.json`：7 条冻结种子清单。`frozen_inputs_sha256.json`：隔离输入哈希。`tracked_snapshot.json`：执行前已跟踪文件哈希。
- `delivery_verification.json`：4 个成品的 ffprobe 信息、SHA-256、完整 ffmpeg 解码成功与关键帧路径；所有原生视频和单屏中间视频也已完整解码。
- 已核对 15397 个已跟踪文件的 SHA-256，零改动；`git diff HEAD` 和 `git status --porcelain --untracked-files=no` 均为空，见 `logs/final_git_*`。冻结隔离源码/配置哈希全部一致。
- `process_cleanup.json`：Gazebo / ROS / RViz 与本任务所有带归属标记的进程均为空。
- 复现入口：`source results/78_advisor_presentation_videos/env.sh`；`python3 -B results/78_advisor_presentation_videos/record_live.py 0 ... 6`（拒绝覆盖既有运行）；后期 `build_media.py`、验收 `verify_delivery.py`、说明 `write_readme.py`。所有输出均留在本目录。
