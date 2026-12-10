from pathlib import Path
import json,csv,math,sys,hashlib,subprocess,os,statistics
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from PIL import Image
P=Path(__file__).resolve().parent; ROOT=P.parents[1]; R3=ROOT/'results/81_weight_tuning_r3_cross_scene'; R4=ROOT/'results/82_steering_braking_rebalance'
sys.path[:0]=[str(ROOT/'results/73_horizon_comparison_v2_20261206'),str(ROOT/'sa_srm_mpc_ros/tools')]
from posthoc_metrics import read_jsonl
from evaluate_wall_smoke import occupied_boxes
rows=json.loads((P/'trial_metrics.json').read_text()); old3=json.loads((R3/'trial_metrics.json').read_text()); old4=json.loads((R4/'trial_metrics.json').read_text())
for r in rows:r['provenance']='new: results/83_soft_yaw_cross_scene'
for r in old4:
 if r['variant']=='C1_yaw_0p1' and r['scenario']=='crossing':
  r=dict(r);r['provenance']='reused read-only: results/82_steering_braking_rebalance';rows.append(r)
(P/'trial_metrics.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
def write(name,rr):
 with (P/name).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rr[0]),extrasaction='ignore');w.writeheader();w.writerows(rr)
write('trial_metrics.csv',rows)
configs=['C0_base','C1_g3','C5_g6_s2000','C1_yaw_0p5','C1_yaw_0p1','C1_yaw_0p04']
allrows=old3+old4+rows
# One row per scene/condition and per-candidate metric columns.
metrics=['outcome','goal_reached','safe_arrival','min_circle_gap_m','min_wall_gap_m','terminal_goal_error_m','arrival_s','posthoc_risk_integral','raw_slsqp_success_fraction','active_rtf','cross_side','max_left_yaw_excursion_deg','max_left_deviation_m']
comparison=[]
for scene in ['crossing','dual','mixed','occlusion']:
 for condition in ['nominal','impaired']:
  d={'scenario':scene,'condition':condition}
  for name in configs:
   source=old3 if name in configs[:3] else old4 if name=='C1_yaw_0p5' else rows
   match=[r for r in source if r['variant']==name and r['scenario']==scene and r['condition']==condition]
   if len(match)!=1:raise ValueError((name,scene,condition,len(match)))
   for k in metrics:d[name+'__'+k]=match[0].get(k)
  comparison.append(d)
write('full_8cell_comparison.csv',comparison)
def get_record(base,r):
 d=base/'trials'/r['attempt'];rec,_=read_jsonl(d/'recording.jsonl');m=json.loads((d/'posthoc_metrics.json').read_text());return rec,m
def pick(rr,name,scene,condition):return next(r for r in rr if r['variant']==name and r['scenario']==scene and r['condition']==condition)
(P/'figures').mkdir(exist_ok=True)
boxes=occupied_boxes(np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int));fig,axes=plt.subplots(4,2,figsize=(12,20),sharex=True,sharey=True,layout='constrained')
for i,scene in enumerate(('crossing','dual','mixed','occlusion')):
 for j,condition in enumerate(('nominal','impaired')):
  ax=axes[i,j]
  for x1,y1,x2,y2 in boxes:
   if -4<x1<4 and -3<y1<6:ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,color='0.87',zorder=0))
  for name,color in [('C1_g3','#df8021'),('C1_yaw_0p1','#16865a'),('C1_yaw_0p04','#2854b2')]:
   rr=old3 if name=='C1_g3' else rows;r=pick(rr,name,scene,condition);base=R3 if name=='C1_g3' else R4 if r['provenance'].startswith('reused') else P
   rec,m=get_record(base,r);od=[x for x in rec if x.get('type')=='odom'];xy=np.array([x['position'][:2] for x in od]);safe=r['safe_arrival'] is True
   if len(xy):ax.plot(xy[:,0],xy[:,1],color=color,ls='-' if safe else '--',label=name+(' · arrived' if r['goal_reached'] else ' · '+str(r['outcome'])));ax.scatter(*xy[-1],marker='o' if safe else 'x',color=color,s=25)
   if name=='C1_yaw_0p04':
    for oid in sorted({x['id'] for x in rec if x.get('type')=='truth' and x.get('id')}):
     pts=np.array([x['position'][:2] for x in rec if x.get('type')=='truth' and x.get('id')==oid]);
     if len(pts):ax.plot(pts[:,0],pts[:,1],':',color='black',alpha=.45,lw=1)
  ax.scatter([0],[4],marker='*',color='black',s=55,zorder=4);ax.set(title=f'{scene} · {condition}',xlim=(-3.2,4.1),ylim=(-2,5),xlabel='x (m)',ylabel='y (m)');ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(fontsize=7,loc='lower right')
fig.suptitle('Cross-scene trajectories; dotted black: obstacle truth; star: goal');fig.savefig(P/'figures/fig1_soft_yaw_cross_scene.png',dpi=160);plt.close(fig)
fig,axes=plt.subplots(1,3,figsize=(18,6),layout='constrained')
for name,color in [('C1_ref','#df8021'),('C1_yaw_0p04','#2854b2'),('C1_yaw_0p1','#16865a'),('C1_yaw_0p5','#a34591')]:
 rr=rows if name=='C1_yaw_0p04' else old4;r=pick(rr,name,'crossing','impaired');rec,m=get_record(P if name=='C1_yaw_0p04' else R4,r);start=m['first_request_ros'];od=[x for x in rec if x.get('type')=='odom' and x['stamp']>=start and (m['goal_stamp_ros'] is None or x['stamp']<=m['goal_stamp_ros'])];xy=np.array([x['position'][:2] for x in od]);t=np.array([x['stamp']-start for x in od]);yaw=np.array([math.degrees(math.atan2(math.sin(x['yaw']-math.pi/2),math.cos(x['yaw']-math.pi/2))) for x in od]);speed=np.array([math.hypot(*x['velocity'][:2]) for x in od]);yaw[np.r_[False,np.abs(np.diff(yaw))>180]]=np.nan
 axes[0].plot(xy[:,0],xy[:,1],label=name,color=color);axes[1].plot(t,yaw,label=name,color=color);axes[2].plot(t,speed,label=name,color=color)
 if name=='C1_yaw_0p04':
  for oid in sorted({x['id'] for x in rec if x.get('type')=='truth' and x.get('id')}):
   pts=np.array([x['position'][:2] for x in rec if x.get('type')=='truth' and x.get('id')==oid]);
   if len(pts):axes[0].plot(pts[:,0],pts[:,1],':',color='black',alpha=.5,label='obstacle truth')
axes[0].set(xlim=(-.45,.35),ylim=(-1,2.5),xlabel='x (m)',ylabel='y (m)',title='Trajectory');axes[0].set_aspect('equal');axes[1].set(xlim=(0,15),xlabel='Time since first request (s)',ylabel='Wrapped yaw − 90° (deg)',title='Heading excursion');axes[2].set(xlim=(0,15),xlabel='Time since first request (s)',ylabel='Speed (m/s)',title='Speed')
for ax in axes:ax.grid(alpha=.25)
axes[1].legend(fontsize=8);fig.suptitle('Crossing, impaired scan');fig.savefig(P/'figures/fig2_crossing_yaw_tradeoff.png',dpi=160);plt.close(fig)
new=[r for r in rows if r['provenance'].startswith('new:')]
post=subprocess.check_output(['git','diff','--binary'],cwd=ROOT);(P/'post_run_tracked.diff').write_bytes(post);pre=(P/'pre_run_tracked.diff').read_bytes()
checks=[];hold=[]
for r in new:
 d=P/'trials'/r['attempt'];checks.append({'variant':r['variant'],'condition':r['condition'],'scenario':r['scenario'],'attempt':r['attempt'],'active_rtf':r['active_rtf'],'runner_exit':r['runner_exit'],'logs_complete':all((d/f).is_file() and (d/f).stat().st_size>0 for f in ('controller.jsonl','recording.jsonl','trial.json','outcome.json','posthoc_metrics.json','launch.log','recorder.log')),'trajectory_complete':r['valid_trajectory'],'truth_complete':r['valid_truth'],'risk_complete':r['valid_risk']})
 if r['scenario']=='occlusion':
  p=d/'posthoc_hold_metrics.json';h=json.loads(p.read_text()) if p.exists() else {};duration=h['execution_end_ros']-h['goal_stamp_ros'] if h.get('execution_end_ros') is not None and h.get('goal_stamp_ros') is not None else None
  hold.append({'attempt':r['attempt'],'audited_post_goal_seconds':duration,'complete':bool(h.get('validity',{}).get('trajectory_complete') and h.get('validity',{}).get('truth_complete') and duration is not None and duration>=7.75)})
images={}
for p in sorted((P/'figures').glob('*.png')):
 try:
  with Image.open(p) as im:im.verify()
  images[p.name]=True
 except Exception:images[p.name]=False
residual=[]
for d in Path('/proc').iterdir():
 if not d.name.isdigit() or int(d.name)==os.getpid():continue
 try:
  args=(d/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace').strip()
  if args and any(k in args for k in ('gzserver','gzclient','sa_srm_mpc','obstacle_extractor')):residual.append({'pid':int(d.name),'args':args})
 except OSError:pass
v={'completed_new_encounters':len(new),'expected_new_encounters':14,'all_14_completed':len(new)==14 and len({(r['variant'],r['scenario'],r['condition']) for r in new})==14 and all(r['runner_exit']==0 for r in new),'all_rtf_at_least_098':len(new)==14 and all(r['active_rtf'] is not None and r['active_rtf']>=.98 for r in new),'all_logs_and_truth_complete':len(new)==14 and all(c['logs_complete'] and c['trajectory_complete'] and c['truth_complete'] and c['risk_complete'] for c in checks),'occlusion_hold_audits':hold,'all_four_occlusion_holds_complete':len(hold)==4 and all(x['complete'] for x in hold),'trials':checks,'images_decodable':images,'all_expected_images_decodable':len(images)==2 and all(images.values()),'tracked_diff_byte_identical':pre==post,'pre_diff_sha256':hashlib.sha256(pre).hexdigest(),'post_diff_sha256':hashlib.sha256(post).hexdigest(),'zero_residual_matching_processes':not residual,'residual_matching_processes':residual}
(P/'verification.json').write_text(json.dumps(v,indent=2)+'\n')
def fmt(x,n=3):return f'{x:.{n}f}' if isinstance(x,(int,float)) and math.isfinite(x) else '—'
lines=['# Soft yaw cross-scene verification','','Each cell is one headless trial, not a statistical estimate. The two C1_yaw_0p1 crossing cells are reused read-only from Round 4; all other candidate cells are new. Safety requires goal arrival, terminal error ≤ 0.10 m, cylinder and wall gaps ≥ 0.02 m, and complete trajectory and truth, including the occlusion hold.','','| Configuration | Safe / 8 | Dual nominal | Dual impaired | Worst cylinder gap (m) | Mean arrival (s) |','|---|---:|---|---|---:|---:|']
for name in configs:
 source=old3 if name in configs[:3] else old4 if name=='C1_yaw_0p5' else rows;rr=[r for r in source if r['variant']==name];safe=sum(r['safe_arrival'] is True for r in rr);gaps=[r['min_circle_gap_m'] for r in rr if isinstance(r.get('min_circle_gap_m'),(int,float))];arr=[r['arrival_s'] for r in rr if isinstance(r.get('arrival_s'),(int,float))];du=[pick(source,name,'dual',c) for c in ('nominal','impaired')]
 lines.append(f"| {name} | {safe}/{len(rr)} | {du[0]['outcome']} ({'safe' if du[0]['safe_arrival'] else 'not safe'}) | {du[1]['outcome']} ({'safe' if du[1]['safe_arrival'] else 'not safe'}) | {fmt(min(gaps) if len(gaps)==8 else None)} | {fmt(statistics.mean(arr) if len(arr)==8 else None,2)} |")
lines+=['','## Crossing detail','','| Configuration | Condition | Safe | Left yaw (°) | Left drift (m) | Min speed (m/s) | Crossing / CPA side | Arrival (s) | SLSQP |','|---|---|---|---:|---:|---:|---|---:|---:|']
for name in ('C1_ref','C1_yaw_0p04','C1_yaw_0p1','C1_yaw_0p5'):
 source=rows if name=='C1_yaw_0p04' else old4
 for condition in ('nominal','impaired'):
  r=pick(source,name,'crossing',condition);lines.append(f"| {name} | {condition} | {r['safe_arrival']} | {fmt(r['max_left_yaw_excursion_deg'],2)} | {fmt(r['max_left_deviation_m'])} | {fmt(r['min_speed_before_cross_mps'])} | {r['cross_side']} / {r['cpa_side']} | {fmt(r['arrival_s'],2)} | {fmt(r['raw_slsqp_success_fraction'],4)} |")
passing=[n for n in ('C1_yaw_0p1','C1_yaw_0p04') if all(r['safe_arrival'] is True for r in rows if r['variant']==n) and len([r for r in rows if r['variant']==n])==8]
lines+=['','## Verdict','',('Eight of eight safe arrivals: '+', '.join(passing)+'.' if passing else 'Neither softer candidate achieved 8/8 safe arrivals in these trials.')]
for name in ('C1_yaw_0p1','C1_yaw_0p04'):
 cross=[r for r in rows if r['variant']==name and r['scenario']=='crossing'];dual=[r for r in rows if r['variant']==name and r['scenario']=='dual'];lines.append(f"{name}: dual outcomes {', '.join(str(r['outcome']) for r in dual)}; crossing yaw excursions {', '.join(fmt(r['max_left_yaw_excursion_deg'],2) for r in cross)}°, crossing sides {', '.join(str(r['cross_side']) for r in cross)}.")
recommend=next((n for n in ('C1_yaw_0p1','C1_yaw_0p04') if n in passing and all(r['cross_side']=='rear' and r['max_left_yaw_excursion_deg']<=10 for r in rows if r['variant']==n and r['scenario']=='crossing')),None)
if recommend:
 p=next(e['parameters'] for e in json.loads((P/'preflight.json').read_text()) if e['variant']==recommend);lines.append(f"Recommend **{recommend}** for Gazebo/RViz inspection: goal_weight={p['goal']}, slack_weight={p['slack']}, control_diagonal={p['R']}, change_diagonal={p['D']}, risk weight=2.0; T=2.0 s, N=20, dt=0.1 s, M=64, v_max=0.28 m/s.")
else:lines.append('Recommend **C1_g3** for Gazebo/RViz inspection on cross-scene safety evidence: goal_weight=3.0, slack_weight=5000.0, control_diagonal=[0.1, 0.001], change_diagonal=[0.2, 0.002], risk weight=2.0; T=2.0 s, N=20, dt=0.1 s, M=64, v_max=0.28 m/s. Its crossing nose-whip remains unresolved.')
lines+=['','The crossing window runs from the first controller request until y exceeds 1.2 m or control ends; yaw is wrapped relative to π/2. Minimum speed additionally requires y ≥ −0.7 m. Crossing-side and closest-approach-side classifications use different instants. Inspect the plotted speed traces before claiming smooth braking. Nominal scans use seed 1; impaired noise is 0.01 m, delay 0.05 s, seeds 4401/4501/4601/4701. Historical runs are matched conditions, not simultaneous or deterministic repeats. See verification.json for completeness, real-time factor, hold audits, tracked diff, and process status.']
(P/'REPORT.md').write_text('\n'.join(lines)+'\n')
print(json.dumps({k:x for k,x in v.items() if k not in ('trials','residual_matching_processes')},indent=2))
