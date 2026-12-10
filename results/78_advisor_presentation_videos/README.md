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

## 播放、预览与验收

全部目标 RTF=1.0、真实 impaired（0.01 m 噪声 + 0.05 s 延迟）。各条首个控制请求对齐为 t_sim=0，按 /clock 和逐帧时间戳重采样为 1× 仿真时间；先到达者定格并显示其真实结果。HUD 使用本次完整预测数组端点与最近完成求解的原始代价，未伪造跳升。
本次 adaptive 遮挡段 θ_end 实际由 3.24 升至 4.00，重捕获后回落到约 3.30；theta0 恒为 0。遮挡是原 77 的近距触发 0.35 s 前方扇区遮挡；adaptive/theta0 保持 λ_R=2.0。
每段成品的开始 / 避障或遮挡 / 结束 PNG 见 [previews/](previews/)。完整运行、HUD 定义、触发时刻及复现说明见 [METHODS.md](METHODS.md)。原生录像与完整日志均在 `runs/`；两次未启动仿真的窗口初始化排障也已留档。
验收完成：4 个成品、7 个原生录像、10 个单屏视频均通过 ffprobe 与 ffmpeg 完整解码；15397 个已跟踪文件哈希零改动，git diff 为空；Gazebo/ROS/RViz 全部退出。凭据：[视频与代码验收](delivery_verification.json)、[进程清理](process_cleanup.json)。
