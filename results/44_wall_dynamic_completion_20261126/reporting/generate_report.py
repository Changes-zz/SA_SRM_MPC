from pathlib import Path
from collections import Counter
import json, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path.cwd();DATA=ROOT/'results/44_wall_dynamic_completion_20261126'
REPORT=ROOT/'docs/04_实验报告与记录/07_墙体场景/scene1_wall_completion_20261126/REPORT.md'
a=json.loads((DATA/'assessment.json').read_text());final=a['final']['runs'];noise=a['impaired']['runs']
def agg(runs):
 ss=[v['summary'] for v in runs.values()]
 return {'count':len(ss),'arrived':sum(s['goal_reached'] for s in ss),
  'min_dynamic_gap_m':min(min(s['dynamic_gap_estimate_m'].values()) for s in ss),
  'min_wall_gap_m':min(s['minimum_wall_gap_estimate_m'] for s in ss),
  'max_p95_s':max(s['solve_p95_s'] for s in ss),
  'min_acceptance':min(s['acceptance_fraction'] for s in ss),
  'counts':dict(sum((Counter(s['perception_counts']) for s in ss),Counter()))}
f,n=agg(final),agg(noise)
sealed=(len(final)==12 and len(noise)==4 and all(a[g]['passed'] and a[g]['source_consistent'] and a[g]['config_consistent'] and a[g]['detector_consistent'] for g in a))
(DATA/'aggregate.json').write_text(json.dumps({'final':f,'impaired':n,'formal_gates_passed':sealed},indent=2)+'\n')
REPORT.parent.mkdir(parents=True,exist_ok=True)
def yes(x): return '是' if x else '否'
def latencyfmt(x): return '缺失' if x is None else f'{x:.3f}'
def gapfmt(x): return f'{x:.4f}' if abs(x)<.01 else f'{x:.3f}'
def pct(x): return '缺失' if x is None else f'{x:.1%}'
def link(p,label): return f'[{label}]({os.path.relpath(p,REPORT.parent)})'
lines=['# scene1 求解与遮挡恢复修复复测（2026-11-26—27）','',
 f'结论：**{"本轮指定正常工况及轻度扰动的既定门槛通过，可进入真机无驱动 dry-run 准备；不覆盖高机动压力工况。" if sealed else "本轮仍有门槛未通过，不作墙体动态正式封板。"}**','',
 '当前保留跟踪与正常 L 墙修改，求解/提交调参已回退；回退后 455 项回归通过。固定视角反复遮挡仍出现 1.9 s 捕获延迟，尚未满足完整重现要求。', '',
 f'统一求解调参候选版 {f["arrived"]}/{f["count"]} 到达，动态/墙体最小净距估计 {f["min_dynamic_gap_m"]:.3f}/{f["min_wall_gap_m"]:.3f} m，单轮采纳率最低 {f["min_acceptance"]:.1%}，各轮 worker elapsed P95 最大 {f["max_p95_s"]*1000:.1f} ms。',
 f'轻度扰动 {n["arrived"]}/{n["count"]} 到达，动态/墙体最小净距估计 {n["min_dynamic_gap_m"]:.3f}/{n["min_wall_gap_m"]:.3f} m，单轮采纳率最低 {n["min_acceptance"]:.1%}，P95 最大 {n["max_p95_s"]*1000:.1f} ms。','',
 f'数据：{link(DATA,"results/44")}；{link(DATA/"CRITERIA.md","运行前口径")}；{link(DATA/"assessment.json","逐项门槛与核销审计")}；此前基线：{link(ROOT/"results/43_wall_dynamic_fix_20261126/assessed","results/43 assessed")}。','',
 '## 实现与回退','', f'候选实现：{link(DATA/"snapshots/candidate/integration/solver.py","solver.py 快照")}；当前保留：{link(ROOT/"sa_srm_mpc_ros/sa_srm_mpc_ros/lidar_tracks.py","lidar_tracks.py")}。', '求解调参候选未通过闭环验收，已回退 solver、integration_config 和提交预留改动到 results/43 的冻结版本。下面第 1–4 项是已尝试并留存于快照的候选实现，**不是当前启用的运行基线**；第 5–6 项跟踪与正常 L 墙修改保留。', '',
 '1. `best` 捕获仅在初值自身可行时受初值目标值约束；初值不满足约束时，允许记录目标较高的可行点。超时入选仍完整通过输入、松弛上界、首步净距、连续墙体、无恶化脱困和父进程有效期检查。',
 '2. 取消 0.085 s 雷达隐藏截断，配置静态总求解预算 0.11 s，并与调用方在线预算取较小值（外部 0.15 s，worker 传入 90%）。目标收敛先用 3e-4；成功但残差过大时，在同一截止时间内精修到 1e-6，不扩大 1e-4 修复上限或 1e-6 独立验证容差。',
 '3. 对低采纳率进行了额外探测：直接收紧 ftol、同预算精修、代数消元与可达路程余量均有完整记录。消元/余量探索未稳定改善采纳率，已从生产代码撤回；对应源码与导数验证保存在 snapshots。最终保留原始完整松弛变量、整个预测时域 0.1 m 名义净距及三步相对位移余量，没有用降低安全要求换采纳率。',
 '4. 调度端为最近实际求解耗时预留有效预测窗口，取消最多只预留 50 ms 的限制；不会扩大预测有效期。',
 '5. 丢失重现采用随丢失时间扩展的空间门控（0.35 m + 0.5 m/s × 丢失记录年龄），仅双方唯一的新生轨迹/相同 UID 可核销对应丢失记录，不污染新后验速度；旧 UID 仍出现或多个目标竞争时保留记录。`max_lost_age=2.5 s` 从最后观测计算；退出与重现核销分别记录。',
 '6. 选定正常拐角遮挡：L 墙空间路径不变，余弦峰值速度从 0.6 降为 0.45 m/s，理论峰值加速度从 0.60 降为 0.3375 m/s²；基础 CV 过程噪声标准差 0.4 m/s² 不变。本轮未引入 NIS 自适应 Q，也不把较低加速度结果外推到此前高机动轨迹。','',
 '## 求解调参候选的独立诊断复测','',
 '| 轮次 | 到达 | 动态净距 m | 墙净距 m | 采纳率 | P95 ms | 匹配 NEES95 覆盖 | 门槛 |',
 '|---|---|---:|---:|---:|---:|---:|---|']
for name,v in final.items():
 s=v['summary'];lines.append(f'| {name} | {"是" if s["goal_reached"] else "否"} | {gapfmt(min(s["dynamic_gap_estimate_m"].values()))} | {s["minimum_wall_gap_estimate_m"]:.3f} | {s["acceptance_fraction"]:.1%} | {s["solve_p95_s"]*1000:.1f} | {pct(s["matched_nees_95_coverage"])} | {"通过" if v["gates_passed"] else ", ".join(v["failed_gates"])} |')
lines += ['', '### 分类与遗漏统计', '', '| 组别 | 未匹配动态样本 | 静态/动态容量遗漏 | 运动目标被记为静态 | 静柱 active 被记为动态 |', '|---|---:|---:|---:|---:|']
for group,runs in [('final',final),('impaired',noise)]:
 c=agg(runs)['counts'];moving=static=0
 for v in runs.values():
  for name,count in v['summary']['classification_matches'].items():
   moving+=count.get('moving_as_static',0);static+=count.get('active_static_as_dynamic',0)
 lines.append(f'| {group} | {c.get("unmatched_dynamic_samples",0)} | {c.get("static_capacity_omitted",0)}/{c.get("dynamic_capacity_omitted",0)} | {moving} | {static} |')
lines += ['', '分类计数依赖真值目标身份匹配；运动目标在余弦折返附近可能短暂停留低速，因此“被记为静态”并不全部等于运动时漏判。具体时刻保留在原始数据。未匹配动态为 0 也不等于所有分类均正确。']
diagnostics={}
for group in ('final','impaired','restored'):
 count=Counter()
 for trial_name in a[group]['runs']:
  for line in (DATA/group/trial_name/'controller.jsonl').read_text().splitlines():
   r=json.loads(line)
   if r.get('event')!='result':continue
   count['results']+=1
   if r.get('accepted'):count['accepted']+=1
   if r.get('fallback_reason')=='budget_candidate':count['budget_candidates']+=1;count['budget_candidates_adopted']+=bool(r.get('accepted'))
   if not r.get('accepted'):
    count['rejected_'+(r.get('fallback_reason') or r.get('reason','unspecified'))]+=1
 diagnostics[group]=dict(count)
(DATA/'solver_diagnostics.json').write_text(json.dumps(diagnostics,indent=2)+'\n')
lines += ['', f'逐项拒收与超时候选采纳计数：{link(DATA/"solver_diagnostics.json","solver_diagnostics.json")}。本轮不能把剩余拒收全部归因于预算；还存在 SLSQP 局部失败、连续墙体守卫、有效期以及负净距后不可达速度状态。未找到满足闭环验收的可靠修复。']
lines += ['', '门槛代码：`dynamic_clearance` 为净距底线失败；`acceptance_below_95` 为采纳率不足；`no_reappearance_after_prior_active_track` 表示该移动轮次未形成已跟踪目标的实墙后再次出现，不能证明重现恢复。']
lines+=['','## L 墙真实遮挡与恢复','', '| 轮次 | 最后实墙重现后的 active 延迟 s | 恢复 0.4 上限延迟 s | 重现时已为 0.4 | 生命周期退出数 | 重现核销数 |','|---|---:|---:|---|---:|---:|']
for name,v in final.items():
 if not name.startswith('occlusion'):continue
 r=v['occlusion_responses'][-1] if v['occlusion_responses'] else {}
 fmt=lambda x:'缺失' if x is None else f'{x:.3f}'
 lines.append(f'| {name} | {fmt(r.get("active_latency_s"))} | {fmt(r.get("cap_recovery_latency_s"))} | {yes(r.get("cap_already_base"))} | {v["lost_counts"].get("lost_aged_out",0)} | {v["lost_counts"].get("lost_reconciled",0)} |')
lines+=['','延迟以目标中心射线从实体 L 墙后重现为起点；完整圆拟合可晚于部分可见。重现时已经恢复 0.4 上限的延迟记 0，不能解读为重现核销在 0 秒完成。丢失假设可能先因有限寿命退休而解除限速，**不等于墙后区域已由激光证实安全**；保留完整逐次时间线及退休/核销计数。','', '## 轻度噪声与延迟（诊断，未进入正式验收）','', '主批次未达标，以下只作为故障范围检查，不代表通过前置条件。四场景各一轮，seed 分别为 4401/4501/4601/4701；在提取器之前对合法有限 range 加 0.01 m 高斯噪声，以仿真时间延迟 0.05 s 后交付。采集时间戳及真值保持，提取器和桥接均消费同一个扰动话题。早期 relay QoS 不兼容的一轮保存在 impaired_qos_failure，并已排除；修正为可靠发布后先完成 170 帧原始提取的 shadow 预检。各轮实际收发、丢弃与交付年龄保存在 assessment.json 的 scan_transport。','', '| 场景 | 到达 | 动态净距 m | 采纳率 | P95 ms | 未匹配动态 | 拆圆 | 门槛 |','|---|---|---:|---:|---:|---:|---:|---|']
for name,v in noise.items():
 s=v['summary'];c=s['perception_counts'];lines.append(f'| {name} | {yes(s["goal_reached"])} | {gapfmt(min(s["dynamic_gap_estimate_m"].values()))} | {s["acceptance_fraction"]:.1%} | {s["solve_p95_s"]*1000:.1f} | {c.get("unmatched_dynamic_samples",0)} | {c.get("visible_raw_split",0)} | {"通过" if v["gates_passed"] else ", ".join(v["failed_gates"])} |')
lines += ['', '轻扰动单轮好于某些无噪声轮次时，也不能抵消无噪声失败；噪声和时序会改变局部最优路径，不能据此归因于噪声改善安全性。', '', '## 回退后保留组合的 L 墙复验', '', 'solver、integration_config、node 的内容已恢复到 results/43 冻结版本；保留重现核销、2.5 s 丢失寿命及正常 L 墙轨迹。下面三轮为回退后额外启动，不能替代四场景完整验收；部分移动轮次只有初次墙后露面，不能据此证明丢失后重现。实际反复遮挡另用固定视角 shadow 验证。', '', '| 轮次 | 到达 | 采纳率 | 动态净距 m | 匹配 NEES95 覆盖 | 最后墙后露面 active / 上限恢复 s | 寿命退出/重现核销 |', '|---|---|---:|---:|---:|---|---|']
for name,v in a.get('restored',{}).get('runs',{}).items():
 s=v['summary'];r=v['occlusion_responses'][-1] if v['occlusion_responses'] else {}
 lines.append(f'| {name} | {yes(s["goal_reached"])} | {s["acceptance_fraction"]:.1%} | {gapfmt(min(s["dynamic_gap_estimate_m"].values()))} | {pct(s["matched_nees_95_coverage"])} | {latencyfmt(r.get("active_latency_s"))} / {latencyfmt(r.get("cap_recovery_latency_s"))} | {v["lost_counts"].get("lost_aged_out",0)}/{v["lost_counts"].get("lost_reconciled",0)} |')
lines += ['', f'回退记录：{link(DATA/"rollback.json","rollback.json")}。求解调参候选保存在 snapshots/candidate，未启用为运行基线。']
shadow=json.loads((DATA/'occlusion_shadow_assessment.json').read_text())
lines += ['', '### 固定视角反复遮挡 shadow', '', f'回退后的正常 L 墙无驱动录制 50 s，观察到 {shadow["repeated_reappearances"]} 次已观测目标在实墙后再现。匹配 NEES95 覆盖 {pct(shadow["summary"]["matched_nees_95_coverage"])}；寿命退出/重现核销为 {shadow["lost_counts"].get("lost_aged_out",0)}/{shadow["lost_counts"].get("lost_reconciled",0)}。本组**未满足每次 active 捕获不超过 1 s**。', '', '| 真实重现 sim s | active 延迟 s | 上限恢复延迟 s | 重现时上限已为 0.4 |', '|---:|---:|---:|---|']
for r in shadow['occlusion_responses']:
 if r['is_reappearance'] and r['had_prior_active']:
  lines.append(f'| {r["wall_reappearance_stamp"]:.3f} | {r["active_latency_s"]:.3f} | {r["cap_recovery_latency_s"]:.3f} | {yes(r["cap_already_base"])} |')
lines += ['', '两次捕获延迟为 1.9/1.7 s。以 11.801 s 的实墙重现为例，原始圆直到 13.701 s 才输出，active 同时建立；这段延迟发生在圆提取阶段，不能靠放宽 lost 匹配解决。近似可见样本匹配 147/284，只有 48 个样本有单个近邻原始圆，表明部分遮挡下稳定圆提取仍不足（近似可见判据也不等于完整圆弧可观测）。', '', '所有重复露面时上限已先恢复到 0.4；因此 0 s 限速延迟主要反映有限假设寿命/激光清理，不证明目标重现已核销。此固定视角组核销计数为零；移动三轮有 3 次核销，但尚未逐事件复核门控距离与新旧 UID，不能确认超过原 0.35 m 门控的新 UID 分支已经实测触发。该特定条件有单元测试覆盖。不能把本次修改描述成已经解决所有重现与遮挡安全问题。', '', f'原始数据与审计：{link(DATA/"restored_occlusion_shadow","restored_occlusion_shadow")}、{link(DATA/"occlusion_shadow_assessment.json","occlusion_shadow_assessment.json")}。']
lines+=['','## 失败迭代与剩余问题','',
 '- `probe/`：首次小修改，crossing 94.1%、L 墙 98.8%；不计最终重复。',
 '- `ftol_1e4_attempt/`：直接收紧到 1e-4，crossing 首轮 71.4%；第二轮保留，第三轮为中断诊断数据，明确不计完整轮次。',
 '- `refined_probe/`：同预算精修与提交预留修复，crossing 79.2%、mixed 75.3%，到达但未通过采纳率。',
 '- `elimination_replay.log`：在历史已经进入冲突的状态回放，代数消元降低耗时，但许多状态仍不可行；仅是诊断，不是最终实现；不把更快的拒收解当成可执行解。',
 '- `eliminated_probe/`：单独消元虽降低耗时，但采纳率 55%/62%，尚未解决模型无解；`reachable_probe/` 可达路程余量探测仍仅约 78%/67%。两项均撤回，未用于最终 12 轮。','']
failed=['固定视角反复遮挡：两次 active 捕获超过 1 s，部分遮挡圆提取不足']+[f'{g}/{name}: '+', '.join(v['failed_gates']) for g in a for name,v in a[g]['runs'].items() if not v['gates_passed']]
lines += [('- 未解决：'+x) for x in failed] or ['- 本轮既定门槛无剩余失败；以下测试范围边界仍保留。']
lines += ['', '## 复现、测试与边界','',
 f'运行脚本：{link(ROOT/"sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py","run_wall_dynamic_suite.py")}；{link(ROOT/"docs/06_场景验证/墙体与动态验证.md","配置与命令指南")}。被测候选源码/工具快照、哈希和回退后完整回归见 {link(DATA/"snapshots/candidate","snapshots/candidate")}、{link(DATA/"validation.json","validation.json")}。',
 '- 候选版相同控制 code/config/提取器库下四类各三次重新启动；单轮墙钟上限 90 s，L 墙到达后再录制 8 s。性能试验不与回归测试/离线评估并发。真值仅录制与离线审计，不进入控制器。',
 '- 净距采用 0.3 m 机器人圆盘、0.2 m 圆柱和理想墙体栅格，对采样轨迹做分段线性最小距离；不是接触传感器或带定位误差的物理碰撞保证。',
 '- P95 是 worker result.elapsed，含该次 Stage 4 预测对齐/风险/优化，非整个 ROS 控制链端到端延迟。NEES 只对门控匹配样本统计；100% 覆盖也不证明精确 95% 校准。',
 '- 仅四轮轻度扰动，不覆盖更大噪声、100 ms 以上延迟、全局寻路、未知目标或高机动折返。此前负净距压力测试失败仍有效。',
 '- 本轮求解器候选失败后，运行代码已回退，不能把候选数据宣称为当前组合的完整验收。尚无真机传感器与底盘联机证据；本轮没有向未知硬件发送驱动命令。真机 dry-run 首先应禁用驱动，核对 TF、时间戳、话题与丢失生命周期策略，再另行进行限速实车测试。','']
REPORT.write_text('\n'.join(lines))
symlink=DATA/'REPORT.md'
if not symlink.exists():symlink.symlink_to(os.path.relpath(REPORT,DATA))
print(json.dumps({'final':f,'impaired':n,'sealed':sealed},ensure_ascii=False))
# Publish compact comparison plot as a standalone scientific artifact.
figdir=DATA/'figures';figdir.mkdir(exist_ok=True)
fig,axs=plt.subplots(1,2,figsize=(13,4),layout='constrained')
for j,g in enumerate(('final','impaired')):
 vals=a[g]['runs'];names=list(vals);x=np.arange(len(names))
 axs[j].bar(x,[vals[k]['summary']['acceptance_fraction']*100 for k in names],color='#277c9a')
 axs[j].axhline(95,color='#c55b48',linestyle='--',label='95% target')
 axs[j].set(ylim=(0,105),ylabel='Accepted results (%)',title='Solver candidate (nominal)' if g=='final' else 'Candidate + mild impairment',xticks=x,xticklabels=names)
 axs[j].tick_params(axis='x',labelrotation=60);axs[j].grid(axis='y',alpha=.2);axs[j].legend()
fig.savefig(figdir/'acceptance.png',dpi=150);plt.close(fig)
# Inspect the worst complete trial geometrically; truth remains audit-only.
worst_name,worst=min(final.items(),key=lambda kv:min(kv[1]['summary']['dynamic_gap_estimate_m'].values()))
trial=DATA/'final'/worst_name
rows=[json.loads(x) for x in (trial/'recording.jsonl').read_text().splitlines()]
robot=sorted((r['stamp'],r['position']) for r in rows if r['type']=='odom')
name=min(worst['summary']['dynamic_gap_estimate_m'],key=worst['summary']['dynamic_gap_estimate_m'].get)
truth=sorted((r['stamp'],r['position']) for r in rows if r['type']=='truth' and r['id']==name)
ot=np.array([r[0] for r in robot]);op=np.array([r[1] for r in robot]);tt=np.array([r[0] for r in truth]);tp=np.array([r[1] for r in truth])
lo=max(ot[0],tt[0]);hi=min(ot[-1],tt[-1]);grid=np.unique(np.r_[ot[(ot>=lo)&(ot<=hi)],tt[(tt>=lo)&(tt<=hi)]])
rp=np.column_stack([np.interp(grid,ot,op[:,j]) for j in range(2)]);cp=np.column_stack([np.interp(grid,tt,tp[:,j]) for j in range(2)])
rel=rp-cp;delta=np.diff(rel,axis=0);den=(delta*delta).sum(axis=1);alpha=np.clip(np.divide(-(rel[:-1]*delta).sum(axis=1),den,out=np.zeros_like(den),where=den>0),0.,1.)
distance=np.linalg.norm(rel[:-1]+alpha[:,None]*delta,axis=1);k=int(np.argmin(distance));a0=alpha[k]
rmin=rp[k]+a0*(rp[k+1]-rp[k]);cmin=cp[k]+a0*(cp[k+1]-cp[k]);when=grid[k]+a0*(grid[k+1]-grid[k])
fig,axs=plt.subplots(1,2,figsize=(11,4),layout='constrained')
from matplotlib.patches import Circle
boxes=np.loadtxt(trial/'map.txt',dtype=int)
for row,col in np.argwhere(boxes==1):
 axs[0].add_patch(Rectangle((col-boxes.shape[1]/2,boxes.shape[0]/2-row-1),1,1,color='#666666',alpha=.4))
axs[0].plot(op[:,0],op[:,1],label='Robot');axs[0].plot(tp[:,0],tp[:,1],label=name)
axs[0].add_patch(Circle(rmin,.3,color='#c55b48',alpha=.3));axs[0].add_patch(Circle(cmin,.2,color='#277c9a',alpha=.4))
axs[0].set(xlim=(-3.5,3.),ylim=(-1.5,4.8),aspect='equal',title=worst_name,xlabel='X (m)',ylabel='Y (m)');axs[0].legend()
axs[1].plot(grid,np.linalg.norm(rel,axis=1)-.5);axs[1].axhline(.02,color='#c55b48',linestyle='--',label='0.02 m floor');axs[1].axhline(0,color='black',linewidth=.8)
axs[1].scatter([when],[distance[k]-.5],color='#c55b48');axs[1].set(xlabel='Simulation time (s)',ylabel='Disc surface gap (m)',title=f'Minimum estimate {distance[k]-.5:.3f} m at {when:.2f} s');axs[1].legend()
for ax in axs:ax.grid(alpha=.2)
fig.savefig(figdir/'worst_clearance.png',dpi=150);plt.close(fig)
(DATA/'worst_clearance.json').write_text(json.dumps({'trial':worst_name,'obstacle':name,'stamp':float(when),'estimated_gap_m':float(distance[k]-.5),'robot_xy':rmin.tolist(),'obstacle_xy':cmin.tolist()},indent=2)+'\n')
with REPORT.open('a') as out:
 out.write('\n## 图形复核\n\n![采纳率]('+os.path.relpath(figdir/'acceptance.png',REPORT.parent)+')\n\n![最差净距轮次]('+os.path.relpath(figdir/'worst_clearance.png',REPORT.parent)+')\n')
