from pathlib import Path
import csv,json,math,sys,subprocess,hashlib,os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
P=Path(__file__).resolve().parent; ROOT=P.parents[1];R3=ROOT/'results/81_weight_tuning_r3_cross_scene';R4=ROOT/'results/82_steering_braking_rebalance';R5=ROOT/'results/83_soft_yaw_cross_scene'
sys.path[:0]=[str(ROOT/'results/73_horizon_comparison_v2_20261206')]
from posthoc_metrics import read_jsonl
rows=json.loads((P/'trial_metrics.json').read_text()); old3=json.loads((R3/'trial_metrics.json').read_text());old4=json.loads((R4/'trial_metrics.json').read_text());old5=json.loads((R5/'trial_metrics.json').read_text());sel=json.loads((P/'selection.json').read_text());winners=sel['winners']
def pick(rr,n,s,c): return next((r for r in rr if r['variant']==n and r['scenario']==s and r['condition']==c),None)
def write(name,rr):
 if rr:
  with (P/name).open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=list(rr[0]),extrasaction='ignore');w.writeheader();w.writerows(rr)
write('part_b_cross_scene_metrics.csv',[r for r in rows if r['scenario']!='crossing'])
configs=['C0_base','C1_g3','C5_g6_s2000','C1_yaw_0p1']+winners
metrics=['outcome','goal_reached','safe_arrival','min_circle_gap_m','min_wall_gap_m','terminal_goal_error_m','arrival_s','posthoc_risk_integral','raw_slsqp_success_fraction','active_rtf','cross_side','cpa_side','max_left_yaw_excursion_deg','max_left_deviation_m','min_speed_before_cross_mps','first_decel_y_m']
comp=[]
for s in ('crossing','dual','mixed','occlusion'):
 for c in ('nominal','impaired'):
  d={'scenario':s,'condition':c}
  for n in configs:
   rr=old3 if n in configs[:3] else old5 if n=='C1_yaw_0p1' else rows;r=pick(rr,n,s,c)
   for k in metrics:d[n+'__'+k]=r.get(k) if r else None
  comp.append(d)
write('full_8cell_comparison.csv',comp)
def odom(base,r):
 d=base/'trials'/r['attempt'];rec,_=read_jsonl(d/'recording.jsonl');m=json.loads((d/'posthoc_metrics.json').read_text());start=m['first_request_ros'];return [x for x in rec if x.get('type')=='odom' and x['stamp']>=start and (m['goal_stamp_ros'] is None or x['stamp']<=m['goal_stamp_ros'])],start
(P/'figures').mkdir(exist_ok=True)
fig,ax=plt.subplots(1,3,figsize=(18,6),layout='constrained')
for n in ['C1_ref']+[e['variant'] for e in json.loads((P/'preflight.json').read_text())]:
 r=pick(old4 if n=='C1_ref' else rows,n,'crossing','impaired')
 if not r:continue
 od,start=odom(R4 if n=='C1_ref' else P,r)
 if not od:continue
 xy=np.array([x['position'][:2] for x in od]);t=[x['stamp']-start for x in od];yaw=np.array([math.degrees(math.atan2(math.sin(x['yaw']-math.pi/2),math.cos(x['yaw']-math.pi/2))) for x in od]);yaw[np.r_[False,np.abs(np.diff(yaw))>180]]=np.nan;speed=[math.hypot(*x['velocity'][:2]) for x in od]
 ax[0].plot(xy[:,0],xy[:,1],label=n);ax[1].plot(t,yaw,label=n);ax[2].plot(t,speed,label=n)
ax[0].set(xlim=(-.45,.35),ylim=(-1,2.5),xlabel='x (m)',ylabel='y (m)',title='Encounter trajectory');ax[0].set_aspect('equal');ax[1].set(xlim=(0,15),xlabel='Time (s)',ylabel='Wrapped yaw − 90° (deg)',title='Heading');ax[2].set(xlim=(0,15),xlabel='Time (s)',ylabel='Speed (m/s)',title='Speed')
for a in ax:a.grid(alpha=.25)
ax[1].legend(fontsize=7);fig.suptitle('Crossing, impaired scan');fig.savefig(P/'figures/fig1_crossing_early_decel_and_yaw.png',dpi=160);plt.close(fig)
if winners:
 fig,axes=plt.subplots(4,2,figsize=(12,20),layout='constrained')
 for i,s in enumerate(('crossing','dual','mixed','occlusion')):
  for j,c in enumerate(('nominal','impaired')):
   a=axes[i,j]
   for n in ['C1_g3']+winners:
    r=pick(old3 if n=='C1_g3' else rows,n,s,c)
    if not r:continue
    od,_=odom(R3 if n=='C1_g3' else P,r);xy=np.array([x['position'][:2] for x in od])
    if len(xy):a.plot(xy[:,0],xy[:,1],label=n,ls='-' if r['safe_arrival'] else '--');a.scatter(*xy[-1],s=20)
   a.scatter([0],[4],marker='*',c='black',s=75);a.set(title=s+' · '+c+(' · goal marked ★' if s=='dual' else ''),xlim=(-3.2,4.1),ylim=(-2,5),xlabel='x (m)',ylabel='y (m)');a.set_aspect('equal');a.grid(alpha=.2);a.legend(fontsize=7)
 fig.suptitle('Cross-scene trajectories; star = goal');fig.savefig(P/'figures/fig2_winners_cross_scene.png',dpi=160);plt.close(fig)
post=subprocess.check_output(['git','diff','--binary'],cwd=ROOT);(P/'post_run_tracked.diff').write_bytes(post);pre=(P/'pre_run_tracked.diff').read_bytes();checks=[];holds=[]
for r in rows:
 d=P/'trials'/r['attempt'];checks.append({'attempt':r['attempt'],'active_rtf':r['active_rtf'],'runner_exit':r['runner_exit'],'logs_complete':all((d/f).is_file() and (d/f).stat().st_size>0 for f in ('controller.jsonl','recording.jsonl','trial.json','outcome.json','posthoc_metrics.json','launch.log','recorder.log')),'trajectory_complete':r['valid_trajectory'],'truth_complete':r['valid_truth'],'risk_complete':r['valid_risk']})
 if r['scenario']=='occlusion':
  h=json.loads((d/'posthoc_hold_metrics.json').read_text());dur=h['execution_end_ros']-h['goal_stamp_ros'] if h.get('execution_end_ros') is not None and h.get('goal_stamp_ros') is not None else None;holds.append({'attempt':r['attempt'],'audited_post_goal_seconds':dur,'complete':bool(h['validity']['trajectory_complete'] and h['validity']['truth_complete'] and dur is not None and dur>=7.75)})
images={}
for name in ('fig1_crossing_early_decel_and_yaw.png','fig2_winners_cross_scene.png'):
 try:
  with Image.open(P/'figures'/name) as im:im.verify()
  images[name]=True
 except Exception:images[name]=False
residual=[]
for d in Path('/proc').iterdir():
 if not d.name.isdigit() or int(d.name)==os.getpid():continue
 try:
  args=(d/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace').strip()
  if args and any(k in args for k in ('gzserver','gzclient','sa_srm_mpc','obstacle_extractor')):residual.append({'pid':int(d.name),'args':args})
 except OSError:pass
expected=12+6*len(winners);complete=len(rows)==expected and len({(r['variant'],r['scenario'],r['condition']) for r in rows})==expected
v={'completed_encounters':len(rows),'expected_encounters':expected,'all_completed':complete and all(r['runner_exit']==0 for r in rows),'all_rtf_at_least_098':complete and all(r['active_rtf'] is not None and r['active_rtf']>=.98 for r in rows),'all_logs_and_truth_complete':complete and all(all(x[k] for k in ('logs_complete','trajectory_complete','truth_complete','risk_complete')) for x in checks),'occlusion_hold_audits':holds,'all_occlusion_holds_complete':len(holds)==2*len(winners) and all(h['complete'] for h in holds),'trials':checks,'images_decodable':images,'tracked_diff_byte_identical':pre==post,'pre_diff_sha256':hashlib.sha256(pre).hexdigest(),'post_diff_sha256':hashlib.sha256(post).hexdigest(),'zero_residual_matching_processes':not residual,'residual_matching_processes':residual}
(P/'verification.json').write_text(json.dumps(v,indent=2)+'\n')
lines=['# Closing-speed risk activation and yaw damping','','Each condition is one trial. Crossing qualification requires 2/2 safe, worst cylinder gap ≥ 0.35 m, mean SLSQP success ≥ 0.98 and mean arrival ≤ 26 s. Selection is lexicographic by yaw, deviation, clearance and arrival, with a different family preferred for Pick 2.','','| Candidate | Safe trials | Dual outcomes | Crossing yaw degrees | Crossing sides |','|---|---:|---|---|---|']
for n in winners:
 rr=[r for r in rows if r['variant']==n];cross=[r for r in rr if r['scenario']=='crossing'];dual=[r for r in rr if r['scenario']=='dual'];lines.append(f"| {n} | {sum(r['safe_arrival'] is True for r in rr)}/{len(rr)} | {', '.join(str(r['outcome']) for r in dual) or 'not tested'} | {', '.join(str(round(r['max_left_yaw_excursion_deg'],2)) for r in cross if r['max_left_yaw_excursion_deg'] is not None)} | {', '.join(str(r['cross_side']) for r in cross)} |")
lines += ['', 'Selection: '+(', '.join(winners) if winners else 'no candidate qualified')+'. See part_a_summary.csv for every candidate and first_decel_y_m; full_8cell_comparison.csv contains historical baselines. The yaw window ends when y exceeds 1.2 m or the controller stops. Side and CPA classifications use different times.']
for family in ('I1','I2','I12'):
 q=[n for n in winners if n.split('_')[0]==family];lines.append(f"{family}: "+('cross-scene evidence is in the scorecard for '+', '.join(q)+'.' if q else 'no selected candidate was tested cross-scene; dual behavior is undetermined.'))
passing=[n for n in winners if len([r for r in rows if r['variant']==n])==8 and all(r['safe_arrival'] is True for r in rows if r['variant']==n) and all(r['cross_side']=='rear' and r['max_left_yaw_excursion_deg'] is not None and r['max_left_yaw_excursion_deg']<=10 for r in rows if r['variant']==n and r['scenario']=='crossing')]
if passing:lines.append('Achieved 8/8 safe and rear pass with ≤10° left yaw: '+', '.join(passing)+'. Viewing path: `export SA_VIEW_MPC_ROOT="'+str(P/'mpc_roots'/passing[0])+'"`.')
else:lines.append('No tested candidate established both 8/8 safe arrival and a rear pass with ≤10° left yaw. No new configuration is recommended as meeting both goals.')
lines+=['','Audits and real-time-factor results are in verification.json. Smoothness should be judged from the speed and heading curves; these trials alone do not establish statistical reliability.']
(P/'REPORT.md').write_text('\n'.join(lines)+'\n')
print(json.dumps({k:x for k,x in v.items() if k not in ('trials','residual_matching_processes')},indent=2))
