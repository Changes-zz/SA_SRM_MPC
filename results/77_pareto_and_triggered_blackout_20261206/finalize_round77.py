import csv,json,subprocess,math,collections
from PIL import Image
from pathlib import Path
O=Path(__file__).resolve().parent;root=O.parents[1]
rows=list(csv.DictReader((O/'part1_trial_metrics.csv').open()));summ=list(csv.DictReader((O/'part1_summary.csv').open()));pairs=list(csv.DictReader((O/'part1_paired_deltas.csv').open()));smoke=json.loads((O/'smoke_verification.json').read_text());manifest=json.loads((O/'tier2_manifest.json').read_text());ids={(r['scenario'],float(r['lambda_r']),int(r['seed']),r['variant']) for r in rows};expected={(s,w,i,v) for s in ('occlusion_recapture_close','heterogeneous_dual') for w in (2.,5.,10.) for i in range(20) for v in ('adaptive','theta0','theta5','no_srm')};invalid=[]
for r in rows:
 try:
  for k in ['min_circle_gap_m','time_penalized_s','path_length_m','posthoc_risk_peak','posthoc_risk_integral','posthoc_risk_mean','mean_slack_per_step','theta_dynamic_range']:
   assert math.isfinite(float(r[k])),k
  assert int(r['safe_arrival']) == (int(r['arrived']) and int(r['collision_free']))
  assert int(r['collision_free']) == (float(r['min_circle_gap_m']) >= .02)
 except Exception as e:invalid.append({'trial_id':r.get('trial_id'),'error':str(e)})
res=[]; ros_gazebo=[]
for p in Path('/proc').iterdir():
 if not p.name.isdigit():continue
 try:
  cmd=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace');env=(p/'environ').read_bytes().split(b'\0')
  if f'SA_EXP76_ROOT={O}'.encode() in env and cmd:res.append({'pid':int(p.name),'command':cmd})
  name=(p/'comm').read_text().strip()
  if name in ('gzserver','gzclient','ros2','roscore','rosmaster','rosout'):ros_gazebo.append({'pid':int(p.name),'command':cmd})
 except OSError:pass
cleanup={'clean':not res,'remaining_owned_children':res,'remaining_ros_gazebo_processes':ros_gazebo,'tracked_diff_stat':subprocess.check_output(['git','diff','--stat'],cwd=root,text=True)};(O/'cleanup.json').write_text(json.dumps(cleanup,indent=2)+'\n')
pngs={}
for path in (O/'figures').glob('*.png'):
 try:
  with Image.open(path) as im:im.verify()
  pngs[path.name]=True
 except Exception:pngs[path.name]=False
ticks=[r for r in rows if not int(r['arrived'])];coll=[r for r in rows if not int(r['collision_free'])];v={'baseline_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=root,text=True).strip(),'part1_records':len(rows),'part1_unique_cells':len(ids),'part1_expected_cells':len(expected),'part1_missing_cells':len(expected-ids),'part1_invalid':invalid,'part1_timeouts':len(ticks),'part1_collisions':len(coll),'png_integrity':pngs,'unit_tests_log':(O/'unit_tests.log').read_text().strip(),'smoke_passed':smoke['passed'],'smoke_successful':sum(c['passed'] for c in smoke['checks']),'smoke_count':len(smoke['checks']),'part2_records':0,'part2_reason':'Preflight same-track recapture gate failed for both seeds; matrix not executed.','cleanup':cleanup};(O/'verification.json').write_text(json.dumps(v,indent=2)+'\n')
txt=['# Round 77: 45-second Pareto study and proximity-trigger smoke', '',f"Frozen commit `{v['baseline_commit']}`. Part 1: {len(rows)}/480 unique trial records, {len(invalid)} numeric or consistency errors. Part 2: smoke gate failed ({v['smoke_successful']}/2), so the 24-trial Gazebo matrix was not run. No 24-trial transition coverage can be estimated.",'','## Part 1', '',f"The 45-second window still censored {len(ticks)}/480 arrivals; it is therefore not an uncensored arrival-time study. {len(coll)}/480 trials failed the specified circle-gap collision-free threshold. Arrival means below condition on arriving within 45 s and can be biased; safe-arrival and penalized-time statistics retain all trials. An unsafe or non-arrival receives 50 s. Integrated risk includes duration exposure.", '', '20 seeds per cell, 8 workers; 3 risk weights and 4 variants per scenario. The original Round 5 exogenous random streams through step 250 were preserved; additional samples extend the horizon. `no_srm` was executed independently for each weight, with risk weight zero in each block. All comparisons are comparator minus adaptive; two-sided matched Wilcoxon, 10,000 paired bootstrap resamples for mean differences, and Holm correction across the three comparisons for each metric and scenario/weight block. All tests, including nonsignificant tests and complete-case counts for arrival time, are in [part1_paired_deltas.csv](part1_paired_deltas.csv). SciPy warned that some tied or small samples require a normal approximation, so those p-values warrant caution. Figure stars indicate nondominated group means across arrival time, minimum gap, and integrated risk; because arrival means condition on arrival, this is not an uncensored individual-level frontier.', '', '| Scenario | λ | Variant | n | Safe arrival | Arrived | Mean gap m | Mean arrival s | Mean risk integral |','|---|---:|---|---:|---:|---:|---:|---:|---:|']
for x in summ:
 def f(k):return f"{float(x[k]):.3f}" if x.get(k) else '—'
 txt.append(f"| {x['scenario']} | {float(x['lambda_r']):g} | {x['variant']} | {x['n']} | {f('safe_arrival_mean')} | {f('arrived_mean')} | {f('min_circle_gap_m_mean')} | {f('arrival_s_mean')} | {f('posthoc_risk_integral_mean')} |")
txt += ['', '[Trial metrics](part1_trial_metrics.csv) · [Summary](part1_summary.csv) · [Paired comparisons](part1_paired_deltas.csv) · [Pareto figure](figures/fig1_uncensored_pareto_frontier.png)', '', '## Part 2 smoke gate', '', 'Both adaptive smoke runs fired one scan-driven blackout and achieved active real-time factor ≥ 0.99. At the 10 Hz scan cadence the 0.55 s interval masked six scans; the first unmasked scan arrived 0.60 s after the trigger. Both target tracks coasted with rising directly logged terminal σ and θ, but the restored detection was assigned `lidar_2` rather than the earlier `lidar_1`. Therefore same-track recovery was not demonstrated in either seed. The requested assumption that a 0.55 s blackout automatically guarantees recapture under a 0.7 s coast limit does not account for scan cadence and observation age. Trigger time/range adjustment alone does not establish a robust fix for that timing limit; no parameter was tuned to the two seed outcomes.', '', 'The 24-run matrix and its four-variant figure and statistics were not generated because the required smoke gate failed. Fixed-θ variants cannot display a θ spike by construction. The smoke receipts, controller traces, trigger logs, [audit](smoke_verification.json), and [diagnostic figure](figures/smoke_track_reassignment_diagnostic.png) are retained. A revised protocol would need to address scan quantization or tracker lifetime and then pass a new smoke gate before the matrix.', '', '## Verification', '', f"Tracked git diff: {'empty' if not cleanup['tracked_diff_stat'] else 'NONEMPTY'}; experiment-owned processes remaining: {len(res)}. The smoke unit tests passed. See [verification.json](verification.json) and [cleanup.json](cleanup.json)."]
(O/'REPORT.md').write_text('\n'.join(txt)+'\n')
print(json.dumps(v,indent=2))
