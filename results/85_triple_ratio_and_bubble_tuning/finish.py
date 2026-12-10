from pathlib import Path
import csv,json,math,subprocess,hashlib,statistics,os,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
P=Path(__file__).resolve().parent;ROOT=P.parents[1];R3=ROOT/'results/81_weight_tuning_r3_cross_scene';R4=ROOT/'results/82_steering_braking_rebalance';R5=ROOT/'results/83_soft_yaw_cross_scene'
sys.path.insert(0,str(ROOT/'results/73_horizon_comparison_v2_20261206'))
from posthoc_metrics import read_jsonl
rows=json.loads((P/'trial_metrics.json').read_text());executions=[json.loads(x) for x in (P/'execution.jsonl').read_text().splitlines()];hist={x:json.loads((d/'trial_metrics.json').read_text()) for x,d in [('r3',R3),('r4',R4),('r5',R5)]};winners=json.loads((P/'selection.json').read_text())['winners'];names=[e['variant'] for e in json.loads((P/'preflight.json').read_text())]
def pick(rr,n,s,c):return next((r for r in rr if r['variant']==n and r['scenario']==s and r['condition']==c),None)
def old(n,s,c):
 for key,d in [('r5',R5),('r4',R4),('r3',R3)]:
  r=pick(hist[key],n,s,c)
  if r and (d/'trials'/r['attempt']/'posthoc_metrics.json').exists():return r,d
 return None,None
def trace(base,r):
 d=base/'trials'/r['attempt']; rec,_=read_jsonl(d/'recording.jsonl');m=json.loads((d/'posthoc_metrics.json').read_text());start=m['first_request_ros'];return [x for x in rec if x.get('type')=='odom' and x['stamp']>=start and (m['goal_stamp_ros'] is None or x['stamp']<=m['goal_stamp_ros'])]
def write(name,rr):
 if rr:
  with (P/name).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rr[0]));w.writeheader();w.writerows(rr)
metrics=['outcome','safe_arrival','min_circle_gap_m','min_wall_gap_m','arrival_s','raw_slsqp_success_fraction','worker_p95_ms','active_rtf','cross_side','cpa_side','max_left_yaw_excursion_deg','max_left_deviation_m','min_speed_before_cross_mps','first_decel_y_m']
comp=[]
for s in ('crossing','dual','mixed','occlusion'):
 for c in ('nominal','impaired'):
  d={'scenario':s,'condition':c}
  for n in ['C0_base','C1_g3','C5_g6_s2000','C1_yaw_0p1','C1_yaw_0p04']+winners:
   r,_=old(n,s,c) if n not in winners else (pick(rows,n,s,c),P)
   for k in metrics:d[n+'__'+k]=r.get(k) if r else None
  comp.append(d)
write('full_8cell_comparison.csv',comp)
(P/'figures').mkdir(exist_ok=True)
fig,ax=plt.subplots(1,3,figsize=(18,6),layout='constrained')
for n in names+['C1_ref','C1_yaw_0p1']:
 r,base=(pick(rows,n,'crossing','impaired'),P) if n in names else old(n,'crossing','impaired')
 if not r:continue
 od=trace(base,r)
 if not od:continue
 xy=np.array([x['position'][:2] for x in od]);yaw=np.array([math.degrees(math.atan2(math.sin(x['yaw']-math.pi/2),math.cos(x['yaw']-math.pi/2))) for x in od]);yaw[np.r_[False,np.abs(np.diff(yaw))>180]]=np.nan;speed=[math.hypot(*x['velocity'][:2]) for x in od]
 ax[0].plot(xy[:,0],xy[:,1],label=n);ax[1].plot(xy[:,1],speed);ax[2].plot(xy[:,1],yaw)
ax[0].set(xlabel='x (m)',ylabel='y (m)',title='Trajectory');ax[1].set(xlabel='y (m)',ylabel='Speed (m/s)',title='Speed');ax[2].set(xlabel='y (m)',ylabel='Yaw relative to north (degrees)',title='Heading')
for a in ax:a.grid(alpha=.25)
ax[0].legend(fontsize=7);fig.suptitle('Crossing, impaired scan');fig.savefig(P/'figures/part_a_crossing_comparison.png',dpi=150);plt.close(fig)
fig,ax=plt.subplots(1,2,figsize=(13,6),layout='constrained')
for n in names+['C1_yaw_0p1','C5_g6_s2000']:
 r,base=(pick(rows,n,'dual','nominal'),P) if n in names else old(n,'dual','nominal')
 if not r:continue
 od=trace(base,r)
 if not od:continue
 xy=np.array([x['position'][:2] for x in od]);
 for a in ax:a.plot(xy[:,0],xy[:,1],label=n)
for a in ax:a.scatter([0],[4],marker='*',c='black');a.set_aspect('equal');a.grid(alpha=.25);a.set(xlabel='x (m)',ylabel='y (m)')
ax[1].set(xlim=(-1,1),ylim=(3,5),title='Docking area');ax[0].set(title='Full trajectory');ax[0].legend(fontsize=7);fig.savefig(P/'figures/part_a_dual_nominal_comparison.png',dpi=150);plt.close(fig)
fig,ax=plt.subplots(1,2,figsize=(15,6),layout='constrained')
for n in winners:
 rr=[r for r in rows if r['variant']==n];cr=[r for r in rr if r['scenario']=='crossing'];du=[r for r in rr if r['scenario']=='dual'];ys=[r['max_left_yaw_excursion_deg'] for r in cr if r['max_left_yaw_excursion_deg'] is not None];ts=[r['arrival_s'] for r in du if r['arrival_s'] is not None];gs=[r['min_circle_gap_m'] for r in rr if r['min_circle_gap_m'] is not None]
 if ys and ts and gs:ax[0].scatter(statistics.mean(ys),statistics.mean(ts),s=400*max(.1,min(gs)),label=f'{n} (gap {min(gs):.2f} m)')
 scenarios=('crossing','dual','mixed','occlusion');ax[1].bar(np.arange(4)+(winners.index(n)-(len(winners)-1)/2)*.23,[sum(r['safe_arrival'] is True for r in rr if r['scenario']==s) for s in scenarios],width=.23,label=n)
ax[0].set(xlabel='Mean crossing left yaw (deg)',ylabel='Mean dual arrival (s)',title='Marker area: worst cylinder gap');ax[1].set(xticks=range(4),xticklabels=['crossing','dual','mixed','occlusion'],ylim=(0,2.2),ylabel='Safe arrivals / 2',title='Scenario outcomes')
for a in ax:a.legend(fontsize=8);a.grid(alpha=.2)
fig.savefig(P/'figures/part_b_full_8cell_tradeoff.png',dpi=150);plt.close(fig)
post=subprocess.check_output(['git','diff','--binary'],cwd=ROOT);(P/'post_run_tracked.diff').write_bytes(post);pre=(P/'pre_run_tracked.diff').read_bytes();checks=[];holds=[]
for r in rows:
 d=P/'trials'/r['attempt'];files=['controller.jsonl','recording.jsonl','posthoc_metrics.json','trial.json','outcome.json','launch.log','recorder.log'];checks.append(dict(attempt=r['attempt'],active_rtf=r['active_rtf'],runner_exit=r['runner_exit'],logs_complete=all((d/f).is_file() and (d/f).stat().st_size for f in files),trajectory_complete=r['valid_trajectory'],truth_complete=r['valid_truth'],risk_complete=r['valid_risk']))
 if r['scenario']=='occlusion':
  h=json.loads((d/'posthoc_hold_metrics.json').read_text());dur=h['execution_end_ros']-h['goal_stamp_ros'] if h.get('execution_end_ros') is not None and h.get('goal_stamp_ros') is not None else None;holds.append(dict(attempt=r['attempt'],audited_post_goal_seconds=dur,complete=bool(h['validity']['trajectory_complete'] and h['validity']['truth_complete'] and dur is not None and dur>=7.75)))
pg=subprocess.run(['pgrep','-a','gzserver|gzclient|safe_mpc_controller|obstacle_extractor'],capture_output=True,text=True);residual=pg.stdout.splitlines()
for proc in Path('/proc').iterdir():
 if not proc.name.isdigit() or int(proc.name)==os.getpid():continue
 try:
  args=(proc/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace').strip()
  if any(k in args for k in ('gzserver','gzclient','safe_mpc_controller','obstacle_extractor')):residual.append(proc.name+' '+args)
 except OSError:pass
expected=24+5*len(winners);complete=len(rows)==expected and len({(r['variant'],r['scenario'],r['condition']) for r in rows})==expected
from PIL import Image
images={}
for image_path in (P/'figures').glob('*.png'):
 try:
  with Image.open(image_path) as im:im.verify()
  images[image_path.name]=True
 except Exception:images[image_path.name]=False
v=dict(images_decodable=images,all_evaluators_success=all(e.get('evaluate_exit')==0 and e.get('posthoc_exit')==0 for e in executions if e['runner_exit']==0 or e['controller_request_seen']),completed_encounters=len(rows),expected_encounters=expected,all_completed=complete and all(r['runner_exit']==0 for r in rows),all_rtf_at_least_098=complete and all(r['active_rtf'] is not None and r['active_rtf']>=.98 for r in rows),all_logs_and_truth_complete=complete and all(all(x[k] for k in ('logs_complete','trajectory_complete','truth_complete','risk_complete')) for x in checks),occlusion_hold_audits=holds,all_occlusion_holds_complete=len(holds)==2*len(winners) and all(h['complete'] for h in holds),trials=checks,tracked_diff_byte_identical=pre==post,pre_diff_sha256=hashlib.sha256(pre).hexdigest(),post_diff_sha256=hashlib.sha256(post).hexdigest(),zero_residual_matching_processes=not residual,residual_matching_processes=residual)
(P/'verification.json').write_text(json.dumps(v,indent=2)+'\n')
summary=list(csv.DictReader((P/'part_a_summary.csv').open()));lines=['# Round 6: triple ratio and bubble tuning','','Each cell is one descriptive trial; no statistical guarantee is implied. See trial_metrics.csv for all per-trial speed, clearance, solver and latency observations. Crossing yaw is measured through the first traversal to y=1.2 m.','', '| Candidate | Safe gate | Mean crossing yaw ° | Crossing arrival s | Dual nominal s | Worst cylinder gap m | Eligible |','|---|---:|---:|---:|---:|---:|---|']
for d in summary:lines.append('| '+ ' | '.join([d['variant'],d['safe_count']+'/3',d['mean_crossing_left_yaw_deg'],d['mean_crossing_arrival_s'],d['dual_nominal_arrival_s'],d['worst_circle_gap_m'],d['eligible']])+' |')
lines+=['','Selected for full validation: '+(', '.join(winners) if winners else 'none')+'.','', '| Winner | Safe cells | Crossing yaw ° | Crossing sides / CPA | Dual arrival s | Worst cylinder gap m | Mean worker P95 ms |','|---|---:|---|---|---|---:|---:|']
for n in winners:
 rr=[r for r in rows if r['variant']==n];cross=[r for r in rr if r['scenario']=='crossing'];dual=[r for r in rr if r['scenario']=='dual'];g=[r['min_circle_gap_m'] for r in rr if r['min_circle_gap_m'] is not None];p=[r['worker_p95_ms'] for r in rr if r['worker_p95_ms'] is not None]
 lines.append(f"| {n} | {sum(r['safe_arrival'] is True for r in rr)}/{len(rr)} | "+', '.join(str(r['max_left_yaw_excursion_deg']) for r in cross)+' | '+', '.join(str(r['cross_side'])+'/'+str(r['cpa_side']) for r in cross)+' | '+', '.join(str(r['arrival_s']) for r in dual)+' | '+(f'{min(g):.3f}' if g else 'n/a')+' | '+(f'{statistics.mean(p):.1f}' if p else 'n/a')+' |')
lines += ['', 'Factor comparisons: A3 vs AB1 isolates bubble deflation and the d_safe change; AB1 vs ABC1 isolates the yaw-rate bound. A1/A2/A3 differ in several factors and do not individually isolate the triple ratios. B1 and AB2 also change closing-speed settings, so their results cannot be attributed to bubble size alone.', '', 'Speed traces appear in the crossing figure; first deceleration, minimum speed and acceleration jitter are reported in the tables. A low minimum speed or earlier deceleration alone does not establish smoothness. The occlusion audit includes post-goal motion and truth support. See verification.json for completeness, measured real-time factor, holds and tracked-diff comparison.']
def fmt(v):
 return f'{v:.2f}' if isinstance(v,(int,float)) and math.isfinite(v) else 'unavailable'
def gate(n):
 return next(d for d in summary if d['variant']==n)
for a,b,explanation in [('A3_ratio_s2k','AB1_synergy_mid','Bubble and d_safe change'),('AB1_synergy_mid','ABC1_full_yaw2','Yaw-rate bound change'),('A1_ratio_base','A2_ratio_strong_yaw','Stronger yaw and goal weights plus automatic scaling')]:
 x,y=gate(a),gate(b)
 lines.append(f"{explanation}: {a} → {b}: gate safe {x['safe_count']}/3 → {y['safe_count']}/3, mean yaw {x['mean_crossing_left_yaw_deg']}° → {y['mean_crossing_left_yaw_deg']}°, dual nominal {x['dual_nominal_arrival_s'] or 'timeout'} s → {y['dual_nominal_arrival_s'] or 'timeout'} s, worst cylinder gap {x['worst_circle_gap_m']} m → {y['worst_circle_gap_m']} m.")
for n in winners:
 rr=[r for r in rows if r['variant']==n and r['scenario']=='crossing']
 lines.append(f"{n} crossing smoothness indicators: first deceleration y (m) {', '.join(fmt(r['first_decel_y_m']) for r in rr)}, minimum pre-crossing speed (m/s) {', '.join(fmt(r['min_speed_before_cross_mps']) for r in rr)}, acceleration jitter RMS (m/s³) {', '.join(fmt(r['acceleration_jitter_rms']) for r in rr)}. Inspect traces for the shape and timing of braking.")
passing=[n for n in winners if len([r for r in rows if r['variant']==n])==8 and all(r['safe_arrival'] is True for r in rows if r['variant']==n) and all(r['max_left_yaw_excursion_deg'] is not None and r['max_left_yaw_excursion_deg']<=15 and (r['cross_side']=='rear' or r['cpa_side']=='rear') and r['arrival_s']<=21 for r in rows if r['variant']==n and r['scenario']=='crossing') and all(r['arrival_s'] is not None and r['arrival_s']<=40 for r in rows if r['variant']==n and r['scenario']=='dual')]
if passing:
 lines+=['', 'These candidates met the numerical 8/8 safety, yaw, pass-side and arrival goals in the observed trials. The braking objective remains unproven: AB1 never dropped below 0.20 m/s in the specified pre-crossing deceleration window, while B1 did so only in the nominal run. The speed traces do not demonstrate consistent early smooth deceleration. AB1 offers the strongest observed speed/clearance trade-off; B1 is an alternative with a slower dual arrival and smaller worst gap.']
 for n in passing:lines+=['',f'Candidate for further testing: `{n}`.','',f'`export SA_VIEW_MPC_ROOT="{P / "mpc_roots" / n}"`']
else:lines+=['','No candidate established all requested speed, yaw, rear-pass and 8/8 safety outcomes; no winner is recommended as meeting the complete objective.']
(P/'REPORT.md').write_text('\n'.join(lines)+'\n')
