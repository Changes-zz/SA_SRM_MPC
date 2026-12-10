import csv,json,math,subprocess,os,hashlib
from pathlib import Path
from PIL import Image
OUT=Path(__file__).resolve().parent;ROOT=OUT.parents[1]
def read(name):
 p=OUT/name
 return list(csv.DictReader(p.open())) if p.exists() else []
def num(v):
 try:return float(v)
 except (ValueError,TypeError):return None
def fmt(v,d=3):
 v=num(v);return f'{v:.{d}f}' if v is not None and math.isfinite(v) else '—'
def save(name,obj):(OUT/name).write_text(json.dumps(obj,indent=2,allow_nan=False)+'\n')
t1=read('tier1_trial_metrics.csv');s1=read('tier1_summary.csv');p1=read('tier1_paired_deltas.csv');t2=read('tier2_trial_metrics.csv');s2=read('tier2_summary.csv');p2=read('tier2_paired_deltas.csv')
manifest=json.loads((OUT/'tier2_manifest.json').read_text());receipts=[json.loads(x) for x in (OUT/'trial_execution.jsonl').read_text().splitlines()] if (OUT/'trial_execution.jsonl').exists() else []
expected1={(s,str(w),str(i),v) for s in ('occlusion_recapture_close','heterogeneous_dual') for w in (2.0,10.0) for i in range(20) for v in ('adaptive','theta0','theta5','no_srm')};actual1={(r['scenario'],r['lambda_r'],r['seed'],r['variant']) for r in t1}
invalid1=[r['trial_id'] for r in t1 if any(num(r.get(k)) is None or not math.isfinite(num(r[k])) for k in ('min_circle_gap_m','time_penalized_s','posthoc_risk_integral','mean_solve_ms','theta_dynamic_range'))]
invalid2=[{'trial_id':r['trial_id'],'errors':r['validity_errors']} for r in t2 if r['validity_errors']]
figs=['fig1_tier1_uncertainty_contrast_ablation.png','fig2_adaptive_theta_dynamics_and_heterogeneity.png','fig3_tier2_gazebo_blackout_ablation.png'];images={}
for f in figs:
 try:
  p=OUT/'figures'/f
  with Image.open(p) as image:
   size=image.size;image.verify()
  images[f]={'valid':True,'size':size}
 except Exception as ex:images[f]={'valid':False,'error':str(ex)}
owned=[];gazebo=[]
for p in Path('/proc').iterdir():
 if not p.name.isdigit() or int(p.name)==os.getpid():continue
 try:
  env=(p/'environ').read_bytes().split(b'\0');args=(p/'cmdline').read_bytes().split(b'\0');cmd=b' '.join(args).decode(errors='replace');exe=Path(os.fsdecode(args[0])).name if args and args[0] else ''
  if f'SA_EXP76_ROOT={OUT}'.encode() in env and cmd:owned.append({'pid':int(p.name),'command':cmd})
  if exe in ('gzserver','gzclient','ros2'):gazebo.append({'pid':int(p.name),'command':cmd})
 except (OSError,IndexError):pass
cleanup={'owned_processes':owned,'remaining_gazebo_ros2_executables':gazebo,'clean':not owned and not gazebo,'scope':'All experiment-owned processes and processes whose executable name is gzserver, gzclient or ros2.'};save('cleanup.json',cleanup)
head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip();diff=subprocess.check_output(['git','diff','--stat'],cwd=ROOT,text=True)
smoke=json.loads((OUT/'smoke_verification.json').read_text()); transitions={v:sum(r.get('pulse'+str(i)+'_transition')=='True' for r in t2) for i,v in [(1,'pulse1_count'),(2,'pulse2_count')]}
verify={'baseline':head,'tracked_git_diff_stat':diff,'tier1_expected':320,'tier1_receipts':len(t1),'tier1_unique_cells':len(actual1),'tier1_expected_cells_match':actual1==expected1,'tier1_validity_errors':invalid1,'tier2_expected':24,'tier2_receipts':len(receipts),'tier2_metrics_rows':len(t2),'tier2_unique_receipts':len(set(r['trial_id'] for r in receipts)),'tier2_validity_errors':invalid2,'smoke':smoke,'target_tracker_transitions':transitions,'figures':images,'cleanup':cleanup,'theta_dynamic_range_note':'Computed across time separately for each obstacle at terminal horizon, correcting the endpoint-pooling value in raw receipt metrics.'}
verify['data_integrity_passed']=bool(head.startswith('0841bbe') and not diff and len(t1)==320 and actual1==expected1 and not invalid1 and len(receipts)==24 and len(t2)==24 and not invalid2 and all(x['valid'] for x in images.values()) and cleanup['clean'])
verify['intended_two_target_transitions_observed_in_all_trials']=transitions['pulse1_count']==24 and transitions['pulse2_count']==24
verify['acceptance_passed']=verify['data_integrity_passed'] and verify['intended_two_target_transitions_observed_in_all_trials']
save('verification.json',verify)
lines=['# High-contrast uncertainty SA-SRM ablation','',f"Frozen baseline `{head[:7]}`. Tier 1: {len(t1)}/320 receipts, {len(invalid1)} rows failing basic numeric checks. Tier 2: {len(receipts)}/24 receipts and {len(invalid2)} rows with recorded validity errors. This report retains unsafe and unsuccessful trials.",'','The Tier 1 results show metric-dependent tradeoffs rather than an across-the-board adaptive advantage. At λ=2 the single-crossing adaptive and θ0 groups both had 17/20 safe arrivals, while risk-off had 19/20; in the dual scenario adaptive and θ0 each had 6/20 and risk-off had 10/20. The diagnostic λ=10 greatly reduced safe arrivals. The inference tables below and CSVs give paired comparisons and uncertainty, rather than treating observed rate differences as significance.','', '## Design and limitations','', 'See [DESIGN.md](DESIGN.md) for scenario generation, matching, statistical families and metric definitions. Tier 1 is a deterministic disc simulation, not Gazebo. Goal proximity alone defines arrival; continuous surface gap ≥0.02 m additionally defines safe arrival. The 30 s penalty for unsafe or unsuccessful Tier 1 runs exceeds the 25 s horizon. Risk is integrated over each observed execution, so comparisons include an exposure-duration effect. The θ min/median/max pool the first and terminal horizon entries; dynamic range is calculated over time at fixed terminal horizon. Solve times reflect eight-worker CPU contention.','', 'Tier 2 uses two frozen scan-sector pulses, but the smoke showed that the first did not mask the target cylinder; only the second showed same-track covariance and θ rise and recovery. This limits claims that the design produced two target occlusions. Individual trial transition counts below are audited separately. The tracker σ is derived directly from recorded covariance; terminal forecast σ is reconstructed from logged posterior requests with the frozen prediction code because the unmodified controller does not log its full σ array. The reconstructed adaptive θ matched logged θ exactly in 275 smoke frames.','', '## Tier 1 descriptive results','', '| Scenario | λ | Variant | n | Safe arrivals | Mean gap (m) | Penalized time (s) | Integrated realized risk |','|---|---:|---|---:|---:|---:|---:|---:|']
for r in s1:
 n=int(r['n']);safe=round(float(r['safe_arrival_mean'])*n)
 lines.append(f"| {r['scenario']} | {r['lambda_r']} | {r['variant']} | {n} | {safe}/{n} | {fmt(r['min_circle_gap_m_mean'])} | {fmt(r['time_penalized_s_mean'])} | {fmt(r['posthoc_risk_integral_mean'])} |")
lines+=['','### Tier 1 Holm-adjusted comparisons','', 'Rows below are the requested principal outcomes with Holm p<0.05; comparator minus adaptive. All comparisons, including nonsignificant tests, bootstrap 95% intervals and solve/slack metrics, are in [tier1_paired_deltas.csv](tier1_paired_deltas.csv). Holm correction is within the three comparators for each metric and block, not across metrics or blocks.','', '| Scenario | λ | Metric | Comparator | Mean Δ | Bootstrap 95% CI | Holm p |','|---|---:|---|---|---:|---|---:|']
for r in p1:
 if r['metric'] in ('safe_arrival','min_circle_gap_m','time_penalized_s','posthoc_risk_integral') and num(r['p_holm']) is not None and float(r['p_holm'])<.05:
  lines.append(f"| {r['scenario']} | {r['lambda_r']} | {r['metric']} | {r['comparison']} | {fmt(r['mean_delta'])} | [{fmt(r['ci_low'])}, {fmt(r['ci_high'])}] | {fmt(r['p_holm'],4)} |")
lines+=['','## Tier 2 smoke and descriptive results','',f"Smoke active RTF: {smoke.get('rtf_active'):.3f}. Second-pulse target tracker σ was 0.050 → 0.108 → 0.050 m; terminal θ was 3.266 → 4.387 → 3.258. Target covariance rise and recapture was observed for pulse 1 in {transitions['pulse1_count']}/{len(t2)} trial traces and pulse 2 in {transitions['pulse2_count']}/{len(t2)}; absence includes target association or trace failures, not proof of no physical occlusion.",'', '| Variant | n | Invalid | Safe fraction | Mean gap (m) | Penalized time (s) | Integrated risk | Worker P95 (ms) |','|---|---:|---:|---:|---:|---:|---:|---:|']
for r in s2:lines.append(f"| {r['variant']} | {r['n']} | {r['invalid_count']} | {fmt(r.get('safe_arrival_mean'))} | {fmt(r.get('min_circle_gap_m_mean'))} | {fmt(r.get('time_penalized_s_mean'))} | {fmt(r.get('posthoc_risk_integral_mean'))} | {fmt(r.get('worker_p95_ms_mean'))} |")
lines+=['','No listed primary Tier 2 comparison reaches Holm-adjusted p<0.05. The requested target uncertainty transition was observed in only 1/24 study trials, so this is not a general high-contrast verification of adaptive SRM. Paired tests and 10,000-resample confidence intervals are in [tier2_paired_deltas.csv](tier2_paired_deltas.csv). Six pairs give limited power; nonsignificant tests do not establish equivalence.','', '| Metric | Comparator | n | Mean Δ | Bootstrap 95% CI | Holm p |','|---|---|---:|---:|---|---:|']
for r in p2:
 if r['metric'] in ('safe_arrival','min_circle_gap_m','time_penalized_s','posthoc_risk_integral','worker_p95_ms'):
  lines.append(f"| {r['metric']} | {r['comparison']} | {r['n']} | {fmt(r['mean_delta'])} | [{fmt(r['ci_low'])}, {fmt(r['ci_high'])}] | {fmt(r['p_holm'],4)} |")
lines+=['','## Verification','',f"Tracked mainline diff empty: {not bool(diff)}. Expected Tier 1 cell set matches: {actual1==expected1}. Valid PNG checks: {sum(x['valid'] for x in images.values())}/3. Experiment-owned and checked ROS/Gazebo process cleanup: {cleanup['clean']}. Data integrity passed: {verify['data_integrity_passed']}; full experiment acceptance passed: {verify['acceptance_passed']}, because the intended two target transitions were not observed consistently. Detailed checks are in [verification.json](verification.json) and [cleanup.json](cleanup.json).",'', 'The initial parallel harness encountered an invalid-speed exception from floating-point boundary drift before some receipts were written. The harness was corrected to clamp only drift within 1e-9 m/s and resumed; existing completed receipts were retained. The single smoke was a separate preflight, not one of the 24 study cells.']
unsafe=[r for r in t2 if r.get('safe_arrival')=='False']
if unsafe:
 lines+=['','## Unsafe Gazebo outcomes','', 'The following reached the goal but had negative cylinder surface gaps under the evaluation disc model. They remain in all trial-level summaries and receive the 90 s penalty.','', '| Trial | Minimum cylinder gap (m) |','|---|---:|']
 lines += [f"| {r['trial_id']} | {fmt(r.get('min_circle_gap_m'))} |" for r in unsafe]
rtfs=[num(r.get('rtf_active')) for r in t2 if num(r.get('rtf_active')) is not None]
if rtfs:lines+=['',f'Active RTF ≥0.99: {sum(x>=.99 for x in rtfs)}/{len(t2)}; observed range {min(rtfs):.4f}–{max(rtfs):.4f}.']
if invalid2:lines+=['','Tier 2 validity errors:']+[f"- {x['trial_id']}: {x['errors']}" for x in invalid2]
(OUT/'REPORT.md').write_text('\n'.join(lines)+'\n')
print(json.dumps({'tier1':len(t1),'tier2':len(receipts),'invalid2':len(invalid2),'transitions':transitions,'acceptance':verify['acceptance_passed']},indent=2))
