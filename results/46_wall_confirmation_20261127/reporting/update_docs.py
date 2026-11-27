#!/usr/bin/env python3
from pathlib import Path
import json
r=Path(__file__).resolve().parents[1];repo=r.parents[1];release=json.loads((r/'release.json').read_text());agg=json.loads((r/'aggregate.json').read_text());a=json.loads((r/'assessment.json').read_text());sealed=release['sealed'];selected=release['selected_min_circle_fit_points'];testcount=release['unit_tests']['tests']
report='scene1_wall_seal_20261127/REPORT.md';full='docs/04_实验报告与记录/07_墙体场景/'+report
all_runs=[t for g in ('final','impaired') for t in a[g]['runs'].values()];gaps=[v for t in all_runs for v in [*t['summary']['dynamic_gap_estimate_m'].values(),t['summary']['minimum_wall_gap_estimate_m']]]
minimum=min(gaps);p95=max(t['summary']['solve_p95_s'] for t in all_runs);arrival=sum(t['summary']['goal_reached'] for t in all_runs)
nees_min=min(t['summary']['matched_nees_95_coverage'] for t in all_runs);capacity=sum(t['tracking_diagnostics'].get(k,0) for t in all_runs for k in ('static_capacity_omitted','dynamic_capacity_omitted'))
repeated=[e for e in a['comparison'][str(selected)]['restored_occlusion_shadow']['occlusion_responses'] if e['is_reappearance'] and e['had_prior_active']];maximum_capture=max(e['active_latency_s'] for e in repeated)
state='scene1 墙体动态已按本轮硬门槛完成仿真封板' if sealed else 'scene1 墙体动态仍未封板'
summary=f'同版本 12 轮无噪声 + 4 轮轻扰动，{arrival}/16 到达；最小净距估计 {minimum:.3f} m，各轮 P95 最大 {p95*1000:.1f} ms，匹配 NEES95 覆盖最低 {nees_min*100:.1f}%，容量遗漏 {capacity}。选定 {selected} 点拟合，固定视角重复遮挡最大 active 捕获延迟 {maximum_capture:.1f} s；{testcount} 项回归通过。'
if not sealed:summary+=' 实测硬门槛仍有失败，详见发布判定。'
p=repo/'README.md';s=p.read_text();end=s.index('## 从哪里开始');intro=f'''# SA-SRM-MPC

基于不确定性预测和谱风险度量的移动机器人局部避障研究项目。核心流程是位置观测 → Kalman 预测 → 自适应谱风险 → 带约束 MPC；提供离线仿真、ROS 2 Humble 适配和 Gazebo Classic 实验环境。

**当前状态：{state}。** 已恢复 results/43 的全时域动态余量，加入新生轨迹两帧确认，确认前缺测不再进入 coasting/lost。ftol、预算和变量结构保持不变。

{summary}采纳率按停车等待与运动期分别报告，作为诊断项；仍有未匹配动态与拆圆样本，完整保留在报告中。见[最新报告]({full})和[运行指南](docs/06_场景验证/墙体与动态验证.md)。

'''
intro+=('`lidar_real.yaml` 已同步本轮算法参数，保留真机输入映射；实际话题、TF、时钟、外参和噪声仍需标定。' if release['real_sync'] else '`lidar_real.yaml` 尚未同步。')+'尚未执行真实硬件 dry-run，见[无驱动接入准备](docs/06_场景验证/真机无驱动准备.md)。\n\n'
p.write_text(intro+s[end:])
p=repo/'docs/PROJECT_STATUS.md';s=p.read_text();lines=s.splitlines()
for i,line in enumerate(lines):
 if line.startswith('| 雷达闭环 |'):lines[i]=f'| 雷达闭环 | 两帧确认、提取/KF/分类、遮挡与控制器消费 | {state}；真机输入 dry-run 待实测 |'
 if line.startswith('| scene1 墙体 |'):lines[i]=f'| scene1 墙体 | {arrival}/16 到达，净距最低 {minimum:.3f} m，P95 最大 {p95*1000:.1f} ms，{testcount} 项回归 | 仿真范围见最新报告；采纳率按停车/运动拆分诊断 |'
s='\n'.join(lines)+'\n';start=s.index('## 最新墙体与雷达证据');end=s.index('## 历史结果',start)
s=s[:start]+f'''## 最新墙体与雷达证据

[2026-11-27 全时域余量与两帧确认最终复测](04_实验报告与记录/07_墙体场景/{report})：**{state}。** {summary}

按本轮用户口径，硬门槛为 16/16 到达、各目标/墙净距估计 ≥0.02 m、单轮 P95 <150 ms、匹配 NEES95 ≥90%、真实重现捕获/上限恢复 ≤1 s、静态与动态容量遗漏 0；采纳率仅作诊断，按 request.state 的 |v|<0.05 m/s 拆分停车与运动。正文保留误检、拆圆、漏检及确认前删除计数。

求解器逐字节恢复 results/43，全时域 dynamic_upper；不改 ftol、预算或变量结构。新生轨迹两帧后发布，确认前缺测直接销毁；已有确认 lost 的唯一恢复可直接 active。五点/四点误检计数相同，但五点实际限速恢复最大 1.248 s 超标；四点捕获最大 0.4 s、恢复最大 0.948 s，最终选四点。真实配置同步和硬件边界见[无驱动接入准备](06_场景验证/真机无驱动准备.md)。

'''+s[end:]
history='- [前一轮前缀余量与稀疏圆拟合候选](04_实验报告与记录/07_墙体场景/scene1_wall_prefix_fit_20261127/REPORT.md)：16/16 到达但有 −0.018 m 净距；该轮前缀修改已回退，失败数据保留。\n\n'
if history not in s:s=s.replace('## 历史结果\n\n','## 历史结果\n\n'+history,1)
start=s.index('## 下一步');s=s[:start]+'''## 下一步

1. 用真实 scan/odom/TF 与实际时钟进行禁驱动 shadow，记录感知、停车/运动期采纳、P95 和遮挡恢复。
2. 实测标定测距噪声、外参及坐标映射；保留完整漏检/误检统计，匹配 NEES 不能覆盖漏检。
3. 接入真实驱动前另验租约与停车链路。当前正常 L 墙仿真结果不覆盖此前高机动折返压力工况。
''';p.write_text(s)
for relative,prefix in [('docs/README.md','04_实验报告与记录/07_墙体场景/'),('docs/04_实验报告与记录/README.md','07_墙体场景/'),('docs/04_实验报告与记录/07_墙体场景/README.md','')]:
 p=repo/relative;s=p.read_text();bullet=f'- [2026-11-27 全时域余量与两帧确认最终复测]({prefix}{report})：{state}，{arrival}/16 到达，最小净距 {minimum:.3f} m；采纳率分停车/运动诊断。\n\n'
 if bullet not in s:
  idx=s.index('- [2026-11-27 前缀硬余量');s=s[:idx]+bullet+s[idx:]
 p.write_text(s)
p=repo/'docs/结果目录说明.md';s=p.read_text();line='| [46_wall_confirmation_20261127](../results/46_wall_confirmation_20261127/) | 全时域余量恢复、两帧确认、5/4 点选型、最终 12+4 轮与发布判定 |\n'
if line not in s:s=s.replace('| [45_wall_prefix_fit_20261127]',line+'| [45_wall_prefix_fit_20261127]')
p.write_text(s)
p=repo/'docs/06_场景验证/墙体与动态验证.md';s=p.read_text();start=s.index('\n\n',s.index('[场景指南]'))+2;end=s.index('## 配置与可见性',start);s=s[:start]+f'{state}。{summary}详见[最终报告](../04_实验报告与记录/07_墙体场景/{report})。\n\n'+s[end:]
s=s.replace('| `min_circle_fit_points` | 4 |',f'| `min_circle_fit_points` | {selected} |').replace('| `min_circle_fit_points` | 5 |',f'| `min_circle_fit_points` | {selected} |')
needle='旧 `roi_radius` 仍可使用'
if '新生轨迹先暂存为 tentative' not in s:s=s.replace(needle,'新生轨迹先暂存为 tentative（hits=1），不发布动态障碍；下一次输入命中后转正 active。确认前缺测或观测过期直接销毁，不进入 coasting/lost。已有 confirmed lost 的双方唯一恢复可直接 active，且不复制旧速度。tentative_count、tentative_discarded_ids 保留诊断，暂存期不声明完整可见。\n\n'+needle)
start=s.index('## 停车冲突与求解检查');end=s.index('在雷达模式中，车辆低速停滞',start)
s=s[:start]+'''## 停车冲突与求解检查

当前 `integration/solver.py` 逐字节恢复 results/43 的全时域动态余量。整个预测时域的动态 slack 上界同时保留 0.1 m 名义净距和 `3*dt*(v_cap+||v_obstacle||)` 相对位移余量；低协方差时几何约束基准同步提高。首步 0.02 m、连续几何与修复后上界检查保留。

ftol、预算和变量结构未再调整：动态/静态并存 ftol=1e-5，雷达静态内部截断 0.085 s，外部请求预算 0.15 s，物理及修复约束检查 1e-6。上一轮仅前三步余量候选发生负净距，保存在历史报告和快照中。

采纳率仅作诊断。按 request.state 的 |v|<0.05 m/s 分停车等待和运动期，报告各自接受、拒收、采纳率和原因；低速桶还包括起步/终点减速。当前硬门槛为到达、净距、P95、匹配 NEES95、真实重现捕获/恢复和容量遗漏。

'''+s[end:];p.write_text(s)
p=repo/'docs/06_场景验证/真机无驱动准备.md';s=p.read_text();start=s.index('\n\n',s.index('[场景指南]'))+2;end=s.index('## 输入映射',start);s=s[:start]+f'{state}。'+('`lidar_real.yaml` 的算法参数已同步，输入映射 /scan、/odom 与 child 速度坐标系保留；测量标准差 0.1 m 仍为待实测的初值。' if release['real_sync'] else '真实配置尚未同步。')+f'见[最终报告](../04_实验报告与记录/07_墙体场景/{report})。当前环境只有 Gazebo 录制，没有真实硬件输入、TF/时钟/外参/噪声标定或硬件 dry-run 证据。\n\n'+s[end:]
s=s.replace('先复制 `lidar_wall_dynamic.yaml` 为实车专用配置，填入实际 scan_topic 及 bridge.odom_topic、bridge.odom_velocity_frame（world/child）。','从已同步的 `lidar_real.yaml` 实车模板开始，核实实际 scan_topic 及 bridge.odom_topic、bridge.odom_velocity_frame（world/child）。');p.write_text(s)
