# 补充图08：完整算法与关闭风险代价的轨迹及控制对比

2026-11-03。与前七张图采用一致的中文16:9版式；PNG为3840×2160，另附SVG。没有修改旧七图、算法、配置、测试或仿真结果，也没有重跑优化。

使用最终验收的前方同向障碍物场景：完整组λ_R=2，关闭风险代价组λ_R=0。两组保持动态安全约束、Slack、Adaptive θ、其他权重及随机种子一致；共同110周期的观测、预测、协方差及随机样本逐元素相同，且配置差异只有risk.weight。

左侧保留两条实际轨迹的完整绕圈段，灰虚线仅展示障碍物0–6s真实轨迹。右侧控制以零阶保持阶梯图表示，每组到达后自然结束，不补零或平滑。时间为离线仿真时间，不是墙钟实时控制时间。

建议图注：**风险代价改变闭环运动与控制取舍。** 本例完整算法的加速度与角速度总变化更小，但到达时间由11.0s增至13.3s，路径长度由7.563m增至9.882m；两组均到达、无实际碰撞并存在绕圈。本图不支持完整算法全面优于关闭风险组的结论。

TV(a)=Σ|Δa|，TV(ω)=Σ|Δω|，均包含相对初始上一实际输入的第一项。最小间距为实际圆形实体表面间距，含执行帧间最近点检查。

来源：/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/comparisons/moving_ahead/{full,lambda_zero}/。
绘图源码：/home/changes/科研/SA_SRM_MPC/tools/make_risk_comparison_figure.py。

复现到新目录：
```bash
cd /home/changes/科研/SA_SRM_MPC
MPLCONFIGDIR=/tmp/sa_srm_mpc_matplotlib python3 -B tools/make_risk_comparison_figure.py --output results/risk_comparison_replay
```

figure_metadata.json保存来源、数值与公平性校核和源码哈希；trajectory_controls.csv为绘图原始数值；preservation_manifest.json保护131个相关旧文件，delivery_checks.json记录最终校核。
