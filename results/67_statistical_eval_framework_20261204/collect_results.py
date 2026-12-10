"""Strict manifest collection; missing and failed cells remain in denominator."""
import argparse,json,sys,difflib
from pathlib import Path
from prepare import OUT,ROOT,SRC,sha,save,protected,source_hashes
from stats_analyze import write_outputs,wilson_interval

def collect(root):
 cells=[c for c in json.loads((OUT/'trials_manifest.json').read_text())['entries'] if c['group']=='nominal']
 receipts=[json.loads(s) for s in (root/'trial_execution.jsonl').read_text().splitlines()] if (root/'trial_execution.jsonl').exists() else []
 assert len({r['trial_id'] for r in receipts})==len(receipts)
 expected={c['trial_id'] for c in cells};assert {r['trial_id'] for r in receipts}<=expected
 rows=[];audit=[]
 for c in cells:
  d=root/'trials'/c['trial_id'];p=d/'posthoc_metrics.json';receipt=next((r for r in receipts if r['trial_id']==c['trial_id']),None)
  if p.exists():
   row=json.loads(p.read_text());assert (row['scenario'],row['group'],row['seed_id'])==(c['scenario'],c['group'],c['seed_id'])
   assert json.loads((d/'trial_spec.json').read_text())==c
  else:row=dict(config_name='58_baseline',scenario=c['scenario'],group=c['group'],seed_id=c['seed_id'],safe_arrival=False,successful_arrival=False,time_penalized_s=90.,validity={'errors':['missing posthoc metrics; retained in denominator']})
  legacy=d/'summary.json'
  if legacy.exists():
   legacy_data=json.loads(legacy.read_text());lg=list(legacy_data.get('dynamic_gap_estimate_m',{}).values())
   row.update(legacy_goal_reached=legacy_data.get('goal_reached'),legacy_last_goal_distance_m=legacy_data.get('last_goal_distance_m'),legacy_min_circle_gap_m=min(lg) if lg else None,legacy_min_wall_gap_m=legacy_data.get('minimum_wall_gap_estimate_m'),legacy_time_basis='Original evaluator full recorded trajectory, including occlusion post-goal8s; posthoc primary ends at goal')
  rows.append(row);audit.append(dict(trial_id=c['trial_id'],completed_receipt=receipt is not None,receipt=receipt,posthoc_present=p.exists(),files={n:sha(d/n) for n in ('trial.json','trial_spec.json','recording.jsonl','controller.jsonl','summary.json','posthoc_metrics.json','outcome.json','commands.json') if (d/n).exists()}))
 save(root/'canonical_rows.json',rows);report=write_outputs(rows,root)
 success=sum(r.get('safe_arrival') is True for r in rows)
 summary=dict(expected=40,completed_receipts=len(receipts),posthoc_present=sum(a['posthoc_present'] for a in audit),safe_arrivals=success,success_wilson_95_ci=wilson_interval(success,40),failed_or_invalid=40-success,paired_status=report['paired_status'],mainline_unchanged=protected()==json.loads((OUT/'protected_sha256.json').read_text()),runtime_unchanged=source_hashes()==json.loads((OUT/'frozen_source_sha256.json').read_text()),trials=audit)
 targets={'worker_p95_below85ms':('worker_p95_ms',lambda v:v<85),'worker_max_below100ms':('worker_max_ms',lambda v:v<100),'acceptance_at_least99pct':('acceptance_fraction',lambda v:v>=.99),'RTF_at_least0.99':('rtf',lambda v:v>=.99)}
 summary['runtime_target_counts']={name:dict(passed=sum(isinstance(r.get(field),(int,float)) and check(r[field]) for r in rows),total=40,failed_or_missing_keys=[[r['scenario'],r['seed_id']] for r in rows if not isinstance(r.get(field),(int,float)) or not check(r[field])]) for name,(field,check) in targets.items()}
 save(root/'verification.json',summary)
 lines=['# 67：58原参数的40轮统计基线','',f"已完成 {len(receipts)}/40 轮；安全到达 {success}/40，Wilson 95%区间 [{summary['success_wilson_95_ci'][0]:.1%}, {summary['success_wilson_95_ci'][1]:.1%}]。失败/无效 {40-success} 轮全部计入，未选择性重跑。",'', '场景与随机输入见冻结manifest；nominal含原雷达固有噪声。66未通过的候选参数未用于本基线。','', '|场景|安全到达|Wilson 95% CI|到达时间均值±SD (s)|最小圆柱净距均值/最差(m)|worker P95均值/最差(ms)|原始SLSQP均值|','|---|---:|---|---|---|---|---|']
 def fmt(v):return '缺失' if v is None else f'{v:.3f}'
 for s in report['single_configuration']:
  m=s['metrics'];ci=s['safe_success_wilson_95_ci'];a=m['arrival_s'];gap=m['min_circle_gap_m'];worker=m['worker_p95_ms']
  lines.append(f"|{s['scenario']}|{s['safe_successes']}/{s['n']}|{ci[0]:.1%}–{ci[1]:.1%}|{fmt(a['mean'])}±{fmt(a['std'])}|{fmt(gap['mean'])}/{fmt(gap['worst'])}|{fmt(worker['mean'])}/{fmt(worker['worst'])}|{fmt(m['raw_slsqp_success_fraction']['mean'])}|")
 lines+=['','`trial_metrics.csv/json`保留全部40轮；`statistical_summary.csv/json`含每场景均值/SD、中位数/IQR、试验级Bootstrap 95%区间与最差值；`verification.json`包含逐轮原始日志哈希及完整性。单配置无算法间配对检验，不产生虚构的显著性结论。','', '时间和风险评价区间为第一条控制请求至首个到达事件或录制结束；失败到达时间单独缺失，time_penalized_s按预声明90s计入。总体Wilson仅作独立伯努利描述，跨场景异质性及闭环调度影响应结合各场景结果解读。','', '真值缺失或断档会导致不能判安全；不能把此类失败自动解释为碰撞。worker指标使用全部result帧，是每轮描述统计，统计推断单位仍为试验。','',f"主线SHA256一致：{summary['mainline_unchanged']}；冻结运行源一致：{summary['runtime_unchanged']}。主线未合入、噪声参数未部署。"]
 lines+=['','实时描述门槛逐轮通过数：'+ '；'.join(f"{name}: {v['passed']}/40" for name,v in summary['runtime_target_counts'].items())+'。各项最差值、缺失和未达标轮次见verification.json。']
 failures=[r for r in rows if not r.get('safe_arrival')]
 if failures:
  lines+=['','## 不安全、未到达或无效轮次','', '|场景/种子|到达事件|终点误差(m)|最小圆柱/墙体净距(m)|轨迹/障碍真值完整|','|---|---|---|---|---|']
  for r in failures:
   v=r.get('validity',{})
   lines.append(f"|{r['scenario']}/{r['seed_id']:02}|{r.get('arrived_event',False)}|{fmt(r.get('terminal_goal_error_m'))}|{fmt(r.get('min_circle_gap_m'))}/{fmt(r.get('min_wall_gap_m'))}|{v.get('trajectory_complete')}/{v.get('truth_complete')}|")
  lines+=['','负净距是本评估使用的机器人/障碍圆盘模型重叠；真值不完整则单独列出，不能自动视为物理碰撞。原始输入相位、速度、延迟与轨迹均保留，当前数据只建立基线，不从单轮推断根因。']
 (root/'baseline_report.md').write_text('\n'.join(lines)+'\n')
 print(json.dumps({k:v for k,v in summary.items() if k!='trials'}))
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=OUT);a=p.parse_args();collect(a.root.resolve())
