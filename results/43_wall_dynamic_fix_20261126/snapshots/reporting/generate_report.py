from pathlib import Path
from collections import Counter
import json,os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
ROOT=Path.cwd();DATA=ROOT/'results/43_wall_dynamic_fix_20261126';BASE=ROOT/'results/42_wall_dynamic_20261126'
REPORT=ROOT/'docs/04_实验报告与记录/07_墙体场景/scene1_wall_dynamic_20261126/REPORT.md'
scenarios=['crossing','dual','mixed','occlusion'];labels={'crossing':'单动态','dual':'双动态','mixed':'动静混合','occlusion':'真实 L 墙遮挡'}
final={f'{s}_{i:02d}':json.loads((DATA/f'assessed/{s}_{i:02d}/summary.json').read_text()) for s in scenarios for i in range(1,4)}
base={f'{s}_{i:02d}':json.loads((BASE/f'{s}_{i:02d}/summary.json').read_text()) for s in scenarios for i in range(1,4)}
def aggregate(runs):
 vals=list(runs.values());return {'runs':len(vals),'arrived':sum(s['goal_reached'] for s in vals),'min_dynamic_gap_m':min(min(s['dynamic_gap_estimate_m'].values()) for s in vals),'min_wall_gap_m':min(s['minimum_wall_gap_estimate_m'] for s in vals),'max_solve_p95_s':max(s['solve_p95_s'] for s in vals),'min_acceptance':min(s['acceptance_fraction'] for s in vals),'unmatched_dynamic_samples':sum(s['perception_counts'].get('unmatched_dynamic_samples',0) for s in vals),'static_capacity_omitted':sum(s['perception_counts'].get('static_capacity_omitted',0) for s in vals),'dynamic_capacity_omitted':sum(s['perception_counts'].get('dynamic_capacity_omitted',0) for s in vals),'visible_truth_samples':sum(s['perception_counts'].get('visible_truth_samples',0) for s in vals),'visible_matched':sum(s['perception_counts'].get('visible_matched',0) for s in vals),'raw_splits':sum(s['perception_counts'].get('visible_raw_split',0) for s in vals),'measured_speed_max_mps':max(s['measured_speed_max_mps'] for s in vals),'below_95_acceptance':[name for name,s in runs.items() if s['acceptance_fraction']<.95]}
a,b=aggregate(base),aggregate(final)
(DATA/'batch_summary.json').write_text(json.dumps({'baseline_triangular_0p4':a,'final_smooth_0p4':b,'final_trials':final,'scope':'Different trajectory acceleration profiles; comparison does not isolate one intervention.'},indent=2)+'\n')
figs=DATA/'figures';figs.mkdir(exist_ok=True)
fig,axs=plt.subplots(1,4,figsize=(15,4.2),constrained_layout=True)
grid=np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int)
colors=['#0072B2','#E69F00','#009E73']
for s,ax in zip(scenarios,axs):
 for row,col in np.argwhere(grid==1):ax.add_patch(Rectangle((col-15,14-row),1,1,color='.78',zorder=0))
 for i,color in enumerate(colors,1):
  rows=[json.loads(x) for x in (DATA/f'assessed/{s}_{i:02d}/recording.jsonl').read_text().splitlines()]
  od=np.array([r['position'] for r in rows if r['type']=='odom']);ax.plot(*od.T,color=color,lw=1.5,label=f'Run {i}')
  if i==1:
   for name in ('r3_a','r3_b','r3_static'):
    tr=np.array([r['position'] for r in rows if r['type']=='truth' and r['id']==name])
    if len(tr):
     if name=='r3_static':ax.add_patch(Circle(tr[0],.2,color='#D55E00',alpha=.7))
     else:ax.plot(*tr.T,':',color='#D55E00',lw=1.5)
 ax.scatter([0],[ -1],marker='o',c='k',s=18);ax.scatter([0],[4],marker='*',c='k',s=75)
 ax.set(xlim=(-4,5),ylim=(-2,6),aspect='equal',xlabel='World X (m)',title=s)
 ax.grid(alpha=.2);ax.set_ylabel('World Y (m)')
axs[0].legend(fontsize=8,loc='lower right');fig.suptitle('scene1: smooth bounded cylinder motion, 0.4 m/s requested cap')
fig.savefig(figs/'trajectories.png',dpi=150);plt.close(fig)
name='occlusion_01';p=DATA/'assessed'/name
rows=[json.loads(x) for x in (p/'recording.jsonl').read_text().splitlines()];timeline=json.loads((p/'occlusion_timeline.json').read_text());od=[r for r in rows if r['type']=='odom'];limits=final[name]['speed_limit_events']
fig,axs=plt.subplots(3,1,figsize=(11,7),sharex=True,constrained_layout=True)
t=np.array([r['stamp'] for r in timeline]);axs[0].step(t,[r['wall_visible'] for r in timeline],where='post',label='Center ray clear of real wall');axs[0].step(t,[r['matched'] for r in timeline],where='post',label='Matched cylinder track',alpha=.7);axs[0].legend(fontsize=8);axs[0].set_ylabel('Boolean')
axs[1].step(t,[r['coasting_count'] for r in timeline],where='post',label='Coasting tracks');axs[1].step(t,[r['occlusion_count'] for r in timeline],where='post',label='Unresolved lost tracks');axs[1].legend(fontsize=8);axs[1].set_ylabel('Track count')
axs[2].plot([r['stamp'] for r in od],[np.linalg.norm(r['velocity']) for r in od],label='Measured speed',lw=1)
if limits:axs[2].step([0]+[r['ros'] for r in limits]+[od[-1]['stamp']],[.4]+[r['target_limit'] for r in limits]+[limits[-1]['target_limit']],where='post',label='Target cap')
axs[2].set(xlabel='Simulation time (s)',ylabel='Speed (m/s)');axs[2].legend(fontsize=8)
for ax in axs:ax.grid(alpha=.2)
fig.suptitle('Real L-wall occlusion: final run 1');fig.savefig(figs/'occlusion_timeline.png',dpi=150);plt.close(fig)
REPORT.parent.mkdir(parents=True,exist_ok=True)
def link(p,label):return f'[{label}]({os.path.relpath(p,REPORT.parent)})'
lines=['# scene1 墙体与动态验证及修复（2026-11-26）','',f'原始基线：{link(BASE,"results/42")}；修复迭代与正式重复：{link(DATA,"results/43")}；{link(ROOT/"docs/06_场景验证/墙体与动态验证.md","运行与配置指南")}。','', '## 结论与边界','',f'最终平滑有界轨迹以 0.4 m/s 请求上限完成 {b["arrived"]}/{b["runs"]} 到达；动态最小净距估计 {b["min_dynamic_gap_m"]:.3f} m，墙体最小净距估计 {b["min_wall_gap_m"]:.3f} m。各轮求解 P95 最大 {b["max_solve_p95_s"]*1000:.1f} ms。', '',f'未匹配动态估计样本（含遮挡外推） {b["unmatched_dynamic_samples"]}，静态/动态容量遗漏 {b["static_capacity_omitted"]}/{b["dynamic_capacity_omitted"]}；可见近似条件下匹配 {b["visible_matched"]}/{b["visible_truth_samples"]}，拆成多圆 {b["raw_splits"]}。这些统计不等同任意墙角、噪声或实车可靠性。','',f'采纳率低于 95% 的轮次：{", ".join(b["below_95_acceptance"]) or "无"}。早期瞬时折返仍有负净距失败，不能据此宣称任意动态运动下封板。目标请求上限不是物理速度硬限制；本批实测最大速度 {b["measured_speed_max_mps"]:.3f} m/s。','', '## 发现的问题与修改','', '1. 将动态 ROI 保持 6.0 m、静态 ROI 设为 2.3 m；正常静态远墙排除不再触发遮挡。容量丢弃、动态截断、coasting、未消除丢失与未处理墙段仍限制速度。范围外圆在出生前过滤。','2. 保留首点计数修补，新增可选曲率门槛与原始点最小二乘圆拟合/径向残差检查，代替直接采用线段的三角外接圆假设。拒绝转换时保留线段；有限观测墙背侧支持的圆保留为静态几何。外部上游源码未改，四份补丁可精确重放。','3. 墙体+动态求解收敛精度改为 1e-5，保留 1e-6 约束检查；停车预测冲突时比较有限转向/加速初值，使用同一风险样本。整个雷达预测时域的动态 slack 上界保留配置 0.1 m 名义物理净距，加上 3 步可执行区间的相对位移余量 `3*dt*(v_cap+||v_obstacle_mean||)`；首步 0.02 m 底线保持不变，修复后再次检查。原执行、连续墙体和过期保护均保留。','4. 近重合原始圆使用最小包围圆合并，避免上游重复增加半径反而拒绝合并，保留当前几何包围性。旧 UID 消失且新观测与原轨迹互为唯一 0.2 m 近邻时延续原轨迹，避免上游定时器 UID 变化制造重复轨迹；有歧义时不合并，真实 coasting/丢失保护保留。修复限速恢复 trace 的记录缺口，使控制循环与场景回调使用同一更新入口。','5. 早期三角往返的速度在端点瞬时反向；0.4 m/s 及一次 0.3 m/s 探测均有负净距，降低车速没有解决根因。正式空间路径不变，改为余弦平滑往返，最大加速度有限。该变更与约束修改共同影响结果，不能把前后改善归因于单一修复。','', '## 失败基线与探索记录','', '| 批次 | 轨迹/修改 | 到达与风险 |','|---|---|---|',f'| results/42 motion 12 轮 | 三角往返，初始墙体动态 profile | {a["arrived"]}/12 到达，但动态最小净距估计 {a["min_dynamic_gap_m"]:.3f} m；未匹配动态估计 {a["unmatched_dynamic_samples"]} 样本 |','| mixed_shadow_01、dual_probe_01 | 原始点圆拟合、收紧 ftol | shadow 无未匹配动态估计；双动态仍有负净距 |','| dual_probe_02、revalidated/* | 停车冲突初值比较 | 单次双动态改善，但独立重复仍失败；mixed_01 中断数据明确标记、不计为完整轮次 |','| dual_probe_03 / 04 | 0.3 m/s / 时域名义净距约束探测 | 三角折返仍有负净距，完整失败记录保留 |','| final/* | 平滑轨迹和名义时域底线 | 首批 12/12 到达且净距通过，但重复建轨与限速残留尚未解决 |','| final_tracking/* | UID 连续关联 | 三轮 L 墙恢复改善，混合首轮负净距截停 |','| verified/* | 近重合圆合并与 0.1 m 名义底线 | 混合第 2 轮负净距，逐轮检查截停 |','| assessed/* | 平滑轨迹 + 时域名义净距和执行区间相对位移余量 + 重复圆合并 + UID 关联 | 见下面各轮完整结果 |','',f'详细迭代：{link(DATA/"ITERATIONS.md","ITERATIONS.md")}；补丁来源：{link(DATA/"detector_patch_provenance.json","源码与重放记录")}。','', '## 正式独立重复','', '| 场景/轮次 | 到达 | 动态净距 m | 墙净距 m | 采纳率 | P95 ms | 未匹配动态样本 | 静态容量遗漏 |','|---|---|---:|---:|---:|---:|---:|---:|']
for name,s in final.items():
 lines.append(f'| {name} | {"是" if s["goal_reached"] else "否"} | {min(s["dynamic_gap_estimate_m"].values()):.3f} | {s["minimum_wall_gap_estimate_m"]:.3f} | {s["acceptance_fraction"]:.1%} | {s["solve_p95_s"]*1000:.1f} | {s["perception_counts"].get("unmatched_dynamic_samples",0)} | {s["perception_counts"].get("static_capacity_omitted",0)} |')
lines += ['',f'![正式重复轨迹]({os.path.relpath(figs/"trajectories.png",REPORT.parent)})','', '单轮墙钟上限 90 s，L 墙到达后额外录制 8 s。机器人由 `(0,-1)` 朝 +Y 到 `(0,4)`；A、B 分别在 y=1.2、3.3 的同一空间区间往返，混合静柱 `(1.4,0)`。L 墙圆柱在 y=2.9、x∈[-3.2,-2]；整条路径在实体墙上方，考虑圆柱半径和 0.5 m 墙体离散膨胀仍合法。真值仅用于录制和离线审计，控制器消费雷达。','', '## 真实 L 墙遮挡','', '| 轮次 | 实墙视线切换 | coasting 帧 | coasting→active | 缺失后重现 | 恢复目标上限次数 | 最后目标上限 m/s |','|---|---:|---:|---:|---:|---:|---:|']
for i in range(1,4):
 s=final[f'occlusion_{i:02d}'];lines.append(f'| {i} | {len(s["wall_visibility_transitions"])} | {s["coasting_frames"]} | {s["active_after_coast"]} | {s["reacquired_after_missing"]} | {s["speed_limit_recovery_events"]} | {s["last_target_speed_limit_mps"]:.2f} |')
responses={}
for i in range(1,4):
 trial=f'occlusion_{i:02d}';item=final[trial]
 timeline=json.loads((DATA/'assessed'/trial/'occlusion_timeline.json').read_text())
 response=[]
 for transition in item['wall_visibility_transitions']:
  if not transition['visible']:continue
  stamp=transition['stamp'];capture=next((r['stamp'] for r in timeline if r['stamp']>=stamp and r['matched'] and r['status']=='active'),None)
  limits=item['speed_limit_events'];previous=[r for r in limits if r['ros']<=stamp]
  already_base=not previous or previous[-1]['target_limit']>=.4-1e-9
  recovered=stamp if already_base else next((r['ros'] for r in limits if r['ros']>=stamp and r['target_limit']>=.4-1e-9),None)
  response.append({'wall_reappearance_stamp':stamp,'capture_latency_s':None if capture is None else capture-stamp,'base_cap_recovery_latency_s':None if recovered is None else recovered-stamp})
 responses[trial]=response
(DATA/'occlusion_responses.json').write_text(json.dumps(responses,indent=2)+'\n')
lines+=['','| 轮次 | 最后一次实墙重现后 active 延迟 s | 恢复 0.4 上限延迟 s |','|---|---:|---:|']
for trial,response in responses.items():
 last=response[-1] if response else {}
 fmt=lambda value:'未记录' if value is None else f'{value:.2f}'
 lines.append(f"| {trial} | {fmt(last.get('capture_latency_s'))} | {fmt(last.get('base_cap_recovery_latency_s'))} |")
lines+=['','[逐次重现数据](../../../../results/43_wall_dynamic_fix_20261126/occlusion_responses.json)。延迟以最后一次中心射线从实墙后重现为起点；完整圆拟合可能晚于部分可见。若重现时已处于 0.4 上限，恢复延迟记 0。尚未消除的旧丢失假设会继续限制速度；恢复偏慢仍需后续处理。']
lines += ['',f'![遮挡与速度时序]({os.path.relpath(figs/"occlusion_timeline.png",REPORT.parent)})','', '视线按真实占用墙盒计算，三射线仅用于近似部分可见性；中心射线变为可见与可拟合为完整圆并不等价。具体源时间戳、轨迹 ID 和限速事件保存在各轮 `occlusion_timeline.json` 与 `summary.json`。','', '## 统计口径与验证','', '- 完整 Python/ROS 回归 445 项通过，3 条既有 SciPy 迭代边界裁剪警告；另编译并运行实际 C++ 圆合并函数验证包围性及分离圆保持独立。','- 逐轮保存地图、配置、源码 SHA256、提取器二进制/库哈希和实际库路径；每轮使用独立启动和新输出目录。','- P95 使用控制 trace 的 result.elapsed，即 worker 内完整 Stage 4 调用耗时，包含预测对齐和风险准备；不是端到端时延。采纳率使用所有 result 帧。','- 净距使用 0.3 m 机器人圆、0.2 m 真值圆柱和分段线性插值；墙体使用理想 1 m 栅格盒。未纳入接触传感器、定位不确定性或采样间加速度界。','- 误分类和 NEES 仅对门控匹配样本统计；真值不完整帧单列，不计为伪动态。近似可见不保证弧长足够拟合。正式结果与三角折返失败分开保存。',f'- {link(DATA/"batch_summary.json","机器可读汇总")}；{link(DATA/"tests.xml","完整回归测试记录")}；{link(DATA/"snapshots","源码快照")}。','', 'L 墙匹配 NEES 的 95% 区间覆盖约 48%–59%，机动/遮挡下的预测分布尚未校准；单动态与混合采纳率约 71%–76%。这些均为当前保留问题。后续仍需保留瞬时/高加速度运动压力测试，完成预测模型/噪声标定、求解采纳率、噪声和延迟验证后再判断封板。']
shadow=json.loads((DATA/'mixed_shadow_assessed/summary.json').read_text())
perception=['## 墙圆兼容与感知质量','',
 f"最终 shadow：可见近似样本 {shadow['perception_counts'].get('visible_matched',0)}/{shadow['perception_counts'].get('visible_truth_samples',0)} 匹配，拆圆 {shadow['perception_counts'].get('visible_raw_split',0)}；半径中位数 {shadow['fitted_radius_p50_m']:.3f} m（含 0.05 m 膨胀，真值半径 0.2 m），匹配位置 RMSE {shadow['matched_position_rmse_m']:.3f} m，匹配 NEES 95% 区间覆盖 {shadow['matched_nees_95_coverage']:.1%}。",
 '', '| 场景（3 轮合计） | 可见匹配 | 拆圆样本 | 未匹配动态估计 | 其中靠墙 | 静柱 active-as-dynamic | 动态角色 as-static | 匹配 NEES 95% 覆盖 |',
 '|---|---:|---:|---:|---:|---:|---:|---:|']
for scene in scenarios:
 group=[final[f'{scene}_{i:02d}'] for i in range(1,4)]
 counts=Counter()
 for item in group:counts.update(item['perception_counts'])
 samples=sum(item['matched_nees_samples'] for item in group)
 coverage=sum((item['matched_nees_95_coverage'] or 0)*item['matched_nees_samples'] for item in group)/samples if samples else 0
 static_error=sum(item['classification_matches'].get('r3_static',{}).get('active_static_as_dynamic',0) for item in group)
 moving_static=sum(value.get('moving_as_static',0) for item in group for value in item['classification_matches'].values())
 perception.append(f"| {scene} | {counts['visible_matched']}/{counts['visible_truth_samples']} | {counts['visible_raw_split']} | {counts['unmatched_dynamic_samples']} | {counts['unmatched_dynamic_near_wall_samples']} | {static_error} | {moving_static} | {coverage:.1%} |")
perception+=['','未匹配估计包含遮挡外推超出 0.6 m 门控和重复轨迹，不能直接等同新增物理目标。动态角色在折返低速期被静态分类也计入表中；这与瞬时速度标签不同。NEES 只覆盖已匹配样本，不能据此证明漏检/遮挡阶段协方差校准。静柱 active-as-dynamic 不含 coasting；全指标和逐轮分类见 summary.json。','']
index=lines.index('## 真实 L 墙遮挡');lines[index:index]=perception
REPORT.write_text('\n'.join(lines)+'\n')
for root in (DATA,BASE):
 p=root/'REPORT.md'
 if p.is_symlink():p.unlink()
 p.symlink_to(os.path.relpath(REPORT,root))
print(json.dumps({'baseline':a,'final':b},indent=2))
