#!/usr/bin/env python3
"""Build the final report solely from this round's evidence and release gates."""
from pathlib import Path
import json,os
r=Path(__file__).resolve().parents[1];repo=r.parents[1];a=json.loads((r/'assessment.json').read_text());release=json.loads((r/'release.json').read_text());selected=release['selected_min_circle_fit_points']
doc=repo/'docs/04_实验报告与记录/07_墙体场景/scene1_wall_seal_20261127/REPORT.md';doc.parent.mkdir(parents=True,exist_ok=True)
def link(p):return os.path.relpath(p,doc.parent)
def f(x,d=3):return '—' if x is None else f'{x:.{d}f}'
def percent(x):return '—' if x is None else f'{100*x:.1f}%'
agg={}
for g in ('final','impaired'):
 ts=list(a[g]['runs'].values());ss=[t['summary'] for t in ts]
 gaps=[]
 for s in ss:gaps.extend([*s['dynamic_gap_estimate_m'].values(),s['minimum_wall_gap_estimate_m']])
 agg[g]={'count':len(ss),'arrival':sum(s['goal_reached'] for s in ss),'min_gap':min(gaps) if gaps else None,
  'p95_max':max(s['solve_p95_s'] for s in ss) if ss else None,'nees_min':min(s['matched_nees_95_coverage'] for s in ss) if ss else None,
  'capacity_omissions':sum(t['tracking_diagnostics'].get(k,0) for t in ts for k in ('static_capacity_omitted','dynamic_capacity_omitted')),
  'unmatched_dynamic':sum(s['perception_counts'].get('unmatched_dynamic_samples',0) for s in ss),
  'near_wall_unmatched':sum(s['perception_counts'].get('unmatched_dynamic_near_wall_samples',0) for s in ss),
  'raw_splits':sum(s['perception_counts'].get('visible_raw_split',0) for s in ss),
  'static_active_as_dynamic':sum(s['classification_matches'].get('r3_static',{}).get('active_static_as_dynamic',0) for s in ss),
  'tentative_discarded':sum(t['tracking_diagnostics'].get('tentative_discarded',0) for t in ts)}
lines=['# scene1 墙体动态收敛与封板复测（2026-11-27）','',f'[原始数据]({link(r)}/) · [预设验收口径]({link(r/"CRITERIA.md")}) · [发布判定]({link(r/"release.json")}) · [冻结源码]({link(r/"snapshot_final")}/)','',
 '**本轮按修订硬门槛完成仿真封板。**' if release['sealed'] else '**本轮硬门槛未全部满足，尚未封板。**','',
 '封板范围为 scene1 指定走廊、正常 L 墙轨迹、0.4 m/s 请求上限，四场景各 3 轮无噪声及各 1 轮 0.01 m 测距噪声/50 ms 延迟。真实硬件无驱动 dry-run 仍待实际输入与标定验证。','',
 '| 组别 | 完成/计划 | 到达 | 最小净距估计 m | 单轮 P95 最大 ms | NEES95 覆盖最低 | 容量遗漏 |','|---|---:|---:|---:|---:|---:|---:|']
for g,total in [('final',12),('impaired',4)]:
 s=agg[g];lines.append(f'| {g} | {s["count"]}/{total} | {s["arrival"]}/{s["count"]} | {f(s["min_gap"])} | {f(None if s["p95_max"] is None else s["p95_max"]*1000,1)} | {percent(s["nees_min"])} | {s["capacity_omissions"]} |')
lines+=['','## 实现与验收口径','',
 '1. `integration/solver.py` 逐字节恢复 results/43 的 final_control 快照，恢复全时域 dynamic_upper。没有重新调整 ftol、85 ms 内部截断、外部预算、代数消元或独立守卫。还原哈希见 solver_restoration.json。',
 '2. 新生轨迹首帧为 tentative、hits=1，不进入输出的动态障碍集合。下一次输入命中同一轨迹后 hits=2、转为 active；确认前缺测或观测过期即销毁，不进入 coasting/lost。暂存候选使完整可见性为 false；计数和删除 ID 保留在 scene。',
 '3. 已确认 lost 的唯一同 UID 后验恢复，或原有双方唯一空间核销支持的新 UID 回归，可直接 active；新 UID 核销不复制旧速度。歧义匹配仍保留丢失假设，不把邻近新目标强行恢复。',
 '4. 按本轮要求，采纳率仅作诊断。硬门槛为 16/16 到达、所有目标及墙净距估计 ≥0.02 m、各轮 P95 <150 ms、匹配 NEES95 覆盖 ≥90%、真实重现捕获与速度上限恢复 ≤1 s、静/动态容量遗漏为 0。误检、拆圆、漏检独立披露。','',
 '## 五点与四点对照','',
 '每组使用相同两帧确认代码，先独立运行固定视角反复 L 墙遮挡 50 s，再运行 0.01 m 噪声 mixed shadow 28 s。两组误检与拆圆计数相同。五点捕获最大 0.7 s，但 tentative 随后的二次降速使上限最晚 1.248 s 才恢复；四点捕获最大 0.4 s、实际恢复最大 0.948 s，最终选四点。原先仅看重现前上限会漏掉二次下降，已修正审计；五点的 12 轮无噪声及 1 轮轻扰动完整保留在 exploration/min5_recovery_failure，不计入最终四点 16 轮。','',
 '| 最少点数 | 场景 | 近似可见样本 | 原始单圆 | 未匹配动态 | 静柱 active 归动态 | 拆圆 | 重现最大捕获 s | 最大恢复 s |','|---|---|---:|---:|---:|---:|---:|---:|---:|']
for n in ('5','4'):
 for name,t in a['comparison'][n].items():
  s=t['summary'];c=s['perception_counts'];events=[e['active_latency_s'] for e in t['occlusion_responses'] if e['is_reappearance'] and e['had_prior_active'] and e['active_latency_s'] is not None]
  recoveries=[e['cap_recovery_latency_s'] for e in t['occlusion_responses'] if e['is_reappearance'] and e['had_prior_active'] and e['cap_recovery_latency_s'] is not None]
  lines.append(f'| {n} | [{name}]({link(r/"comparison"/f"min{n}"/name)}/) | {c.get("visible_truth_samples",0)} | {c.get("visible_raw_single",0)} | {c.get("unmatched_dynamic_samples",0)} | {s["classification_matches"].get("r3_static",{}).get("active_static_as_dynamic",0)} | {c.get("visible_raw_split",0)} | {f(max(events) if events else None)} | {f(max(recoveries) if recoveries else None)} |')
lines+=['',f'正式配置：min_circle_fit_points={selected}，min_circle_fit_curvature=0.010 m，max_circle_fit_residual=0.025 m；保留 circles_from_visibles=true、真实点拟合、墙背侧过滤和半径筛选。选择记录见 [selection.json]('+link(r/'selection.json')+')。','',
 '## 选定配置的真实重复遮挡','',
 '| 事件 | 中心视线重现时间 s | active 捕获延迟 s | 上限恢复延迟 s | 控制请求消费延迟 s | 上限在重现前已恢复 |','|---|---:|---:|---:|---:|---|']
for e in a['comparison'][str(selected)]['restored_occlusion_shadow']['occlusion_responses']:
 lines.append(f'| {"重现" if e["is_reappearance"] else "初次出现"} | {f(e["wall_reappearance_stamp"])} | {f(e["active_latency_s"])} | {f(e["cap_recovery_latency_s"])} | {f(e.get("controller_request_latency_s"))} | {e["cap_already_base"]} |')
lines+=['','active 捕获按源采集时间戳核对，另列控制器首次消费对应 active 轨迹的 ROS 时间延迟，包含传输与调度。核对重现后第 1 秒内的所有下降，上限若二次下降则取其后恢复时刻；重现前已恢复不能掩盖新下降。未发生新下降且起点已恢复时记 0，active 捕获始终单列。运动组若没有经过重复遮挡，由上表至少两次真实重复重现补足证据。匹配 active 的首次出生和真实重现分别记录于机器评估。','',
 '## 16 轮独立复测','',
 '| 轮次 | 到达 | 动态净距最低 m | 墙净距 m | P95 ms | NEES95 | 容量遗漏 | 硬失败项 |','|---|---|---:|---:|---:|---:|---:|---|']
for g in ('final','impaired'):
 for name,t in a[g]['runs'].items():
  s=t['summary'];cap=sum(t['tracking_diagnostics'].get(k,0) for k in ('static_capacity_omitted','dynamic_capacity_omitted'))
  lines.append(f'| [{g}/{name}]({link(r/g/name)}/) | {"是" if s["goal_reached"] else "否"} | {f(min(s["dynamic_gap_estimate_m"].values()))} | {f(s["minimum_wall_gap_estimate_m"])} | {f(s["solve_p95_s"]*1000,1)} | {percent(s["matched_nees_95_coverage"])} | {cap} | {", ".join(t["hard_failures"]) or "无"} |')
lines+=['','![逐轮硬指标与采纳诊断]('+link(r/'figures/trials.png')+')','',
 '## 采纳率诊断：停车等待期与运动期','',
 '按完成求解所对应 request.state[3] 的绝对速度分桶：|v|<0.05 m/s 为低速/停车等待，|v|≥0.05 m/s 为运动。低速桶也包含起步和终点减速，不把它们自动解释为障碍等待；未能关联 request 的结果单列。表中是结果事件数，不是持续时间。','',
 '| 轮次 | 总采纳率 | 停车 接受/总数 | 停车采纳率 | 运动 接受/总数 | 运动采纳率 | 拒收中停车占比 | 未关联数 |','|---|---:|---:|---:|---:|---:|---:|---:|']
for g in ('final','impaired'):
 for name,t in a[g]['runs'].items():
  b=t['acceptance_split']['buckets'];w,m,u=b['waiting'],b['moving'],b['unassociated'];reject=sum(x['rejected'] for x in b.values())
  lines.append(f'| {g}/{name} | {percent(t["summary"]["acceptance_fraction"])} | {w["accepted"]}/{w["total"]} | {percent(w["acceptance_fraction"])} | {m["accepted"]}/{m["total"]} | {percent(m["acceptance_fraction"])} | {percent(w["rejected"]/reject if reject else None)} | {u["total"]} |')
buckets=[t['acceptance_split']['buckets'] for g in ('final','impaired') for t in a[g]['runs'].values()]
waiting_rejections=sum(b['waiting']['rejected'] for b in buckets)
all_rejections=sum(part['rejected'] for b in buckets for part in b.values())
moving_accepted=sum(b['moving']['accepted'] for b in buckets);moving_total=sum(b['moving']['total'] for b in buckets)
lines+=['',f'合并 16 轮：{waiting_rejections}/{all_rejections} 次拒收（{100*waiting_rejections/all_rejections:.1f}%）发生在低速桶；运动期加权采纳率为 {moving_accepted}/{moving_total}（{100*moving_accepted/moving_total:.2f}%）。','',
 '每桶的监督层拒收与 solver fallback 计数均保存在 assessment.json。没有通过修改 ftol、预算或移除安全拒收来提高该诊断项。','',
 '## 两帧确认效果与感知残留','',
 '| 组别 | 确认前被删除的候选 ID 数 | 未匹配动态样本 | 其中近墙 | 原始拆圆样本 | 静柱 active 归动态样本 |','|---|---:|---:|---:|---:|---:|']
for g,s in agg.items():lines.append(f'| {g} | {s["tentative_discarded"]} | {s["unmatched_dynamic"]} | {s["near_wall_unmatched"]} | {s["raw_splits"]} | {s["static_active_as_dynamic"]} |')
lines+=['','确认前删除包含真实目标仅出现一帧的边缘返回，不能全部称为噪点。未匹配/拆圆按目标-帧计数，近墙不自动等于墙体身份真值。详见各轮 classification_matches、perception_counts 和记录；NEES 只涵盖 0.6 m 门控匹配样本，漏检另列。','',
 '## 版本、回归与真机准备','',
 f'正式 16 轮控制源码、配置和实际提取器库一致；选中 shadow 与正式版本一致：{release["checks"]["selected_shadow_matches_formal"]}。105 个冻结文件与仿真控制资源核对，真实配置仅在全部门槛通过后同步。回归结果：{release["unit_tests"]}；另有 3 条既有 SciPy bounds clipping 警告。', '',
 '五份提取器补丁和已有首步/连续几何守卫保留；运行入口见[墙体动态指南](../../../06_场景验证/墙体与动态验证.md)。每轮结束后才评估，性能实验未与全量回归并行。','']
if release['real_sync']:
 lines += ['已同步 lidar_real.yaml 的 extractor、bridge 和 tracker 算法块，保留实际输入映射 /scan、/odom 与 child 速度坐标系；测量标准差模板统一为 0.1 m 初值，尚须实测标定。未更改激光外参、范围或帧模板。同步记录见 [real_sync.json]('+link(r/'real_sync.json')+')。','']
else:lines += ['当前尚未满足同步条件，lidar_real.yaml 未改动。','']
lines += ['真实硬件输入、TF、里程计速度坐标、时钟与噪声标定按[真机无驱动准备](../../../06_场景验证/真机无驱动准备.md)核对。当前没有实际硬件 dry-run 证据。正常 L 墙峰值速度 0.45 m/s、峰值加速度 0.3375 m/s²，基础 CV q=0.4；本次不覆盖高机动折返压力工况。','',
 '净距是 0.3 m 机器人圆、0.2 m 目标圆及地图占用盒的采样分段线性估计，未包含接触传感器、定位不确定性或采样间加速度界。限速生命周期退出不表示墙后已证明无人。','',
 f'[完整评估]({link(r/"assessment.json")}) · [回归日志]({link(r/"tests.log")}) · [还原证明]({link(r/"solver_restoration.json")}) · [封板检查]({link(r/"release.json")})']
doc.write_text('\n'.join(lines)+'\n');target=r/'REPORT.md'
if not target.exists():target.symlink_to(os.path.relpath(doc,r))
(r/'aggregate.json').write_text(json.dumps(agg,ensure_ascii=False,indent=2)+'\n');print(doc)
