from pathlib import Path
import sys,json,csv,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'results/73_horizon_comparison_v2_20261206'),str(ROOT/'sa_srm_mpc_ros/tools')]
from posthoc_metrics import read_jsonl
from horizon_metrics import front
from evaluate_wall_smoke import occupied_boxes
spec=json.loads((OUT/'preflight.json').read_text());spec += [dict(e,variant=e['variant']+'_launch_recovery') for e in spec if (OUT/'trials'/(e['variant']+'_launch_recovery')).exists()];rows=[];traces={}
for entry in spec:
 name=entry['variant'];d=OUT/'trials'/name;p=d/'posthoc_metrics.json'; outcome=json.loads((d/'outcome.json').read_text()).get('outcome') if (d/'outcome.json').exists() else 'incomplete'
 m=json.loads(p.read_text()) if p.exists() else {}; valid=m.get('validity',{}); trace,_=read_jsonl(d/'controller.jsonl');record,_=read_jsonl(d/'recording.jsonl');traces[name]=record
 result=[r for r in trace if r.get('event')=='result'];ticks=[r for r in trace if r.get('event')=='watchdog_tick' and isinstance(r.get('ros'),(int,float)) and isinstance(r.get('steady'),(int,float)) and m.get('first_request_ros') is not None and r['ros']>=m['first_request_ros']]
 active=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady'] else None
 f=front(record,m,'crossing') if m and record else {};cs=f.get('cross_side'); cs=cs if cs in ('front','rear') else 'indeterminate'
 costs=[r['costs'] for r in result if isinstance(r.get('costs'),dict) and all(isinstance(r['costs'].get(k),(int,float)) and math.isfinite(r['costs'][k]) for k in ('goal','control','risk','slack','total'))]
 totals=[c['total'] for c in costs if c['total']>0]; shares={k:float(np.mean([c[k]/c['total'] for c in costs if c['total']>0])) if totals else None for k in ('goal','control','risk','slack')}
 row={'variant':name,**entry['parameters'],'outcome':outcome,'goal_reached':m.get('arrived_event') if m else None,'safe_arrival':m.get('safe_arrival') if valid.get('trajectory_complete') and valid.get('truth_complete') else None,'valid_trajectory':valid.get('trajectory_complete',False),'valid_truth':valid.get('truth_complete',False),'valid_risk':valid.get('risk_complete',False),'validity_errors':'; '.join(valid.get('errors',[]))}
 for k in ('min_circle_gap_m','min_wall_gap_m','terminal_goal_error_m','arrival_s','path_length_m','mean_speed_mps','low_speed_duration_s','posthoc_risk_peak','posthoc_risk_integral','acceptance_fraction','raw_slsqp_success_fraction','worker_p50_ms','worker_p95_ms','worker_max_ms'):row[k]=m.get(k)
 row.update(cross_side=cs,cpa_side=f.get('cpa_side','indeterminate'),front_pass=(cs=='front') if cs in ('front','rear') else None,min_speed_before_cross_mps=f.get('robot_speed_min_before_cross_mps'),yield_duration_s=f.get('yield_duration_s'),acceleration_jitter_rms=m.get('acceleration_jitter_rms_mps3'),angular_velocity_rms=m.get('angular_velocity_rms_radps'),active_rtf=active,status8_retry_rate=float(np.mean([str(r.get('message','')).startswith('status8_scaled_retry; ') for r in result])) if result else None,slack_active_fraction=float(np.mean([c['slack']>1e-12 for c in costs])) if costs else None,mean_slack_per_step=float(np.mean([c['slack']/20 for c in costs])) if costs else None,**{k+'_share':v for k,v in shares.items()})
 rows.append(row)
(OUT/'trial_metrics.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
with (OUT/'trial_metrics.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
(OUT/'figures').mkdir(exist_ok=True)
groups=[('goal','Goal weight', ['goal_0p1','goal_0p3','base_impaired','goal_3p0','goal_10p0']),('control','Control multiplier',['base_impaired','ctrl_10x','ctrl_50x','ctrl_200x']),('slack','Slack weight',['slack_200','slack_1000','base_impaired','slack_20000']),('risk','Risk weight',['base_impaired','risk_10','risk_30']),('speed','Speed limit',['base_impaired','vmax_0p45','vmax_0p60'])]
lookup={r['variant']:r for r in rows}; groups=[(k,l,[n+'_launch_recovery' if n+'_launch_recovery' in lookup else n for n in ns]) for k,l,ns in groups];boxes=occupied_boxes(np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int));fig,axes=plt.subplots(1,5,figsize=(19,5.5),sharex=True,sharey=True,layout='constrained')
for ax,(key,label,names) in zip(axes,groups):
 for x1,y1,x2,y2 in boxes:
  if -4<x1<4 and -3<y1<6:ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,color='0.85',zorder=0))
 obstacle_drawn=False
 for j,name in enumerate(names):
  rec=traces.get(name,[]); od=[r for r in rec if r.get('type')=='odom'];truth=[r for r in rec if r.get('type')=='truth' and r.get('id')=='r3_a']
  if od:
   xy=np.asarray([r['position'][:2] for r in od]);r=lookup[name];ax.plot(xy[:,0],xy[:,1],lw=3 if name.startswith('base_impaired') else 1.8,color='black' if name.startswith('base_impaired') else None,linestyle='--' if name.startswith('base_impaired') else '-',label=f"{r[key]:g}: {r['cross_side']}"); marker='x' if r['min_circle_gap_m'] is not None and r['min_circle_gap_m']<0 else '^' if r['cross_side']=='front' else 'v' if r['cross_side']=='rear' else 'o'; ax.scatter(xy[-1,0],xy[-1,1],marker=marker,s=35,zorder=5)
  if truth and not obstacle_drawn:
   obstacle_drawn=True
   q=np.asarray([r['position'][:2] for r in truth]);ax.plot(q[:,0],q[:,1],':',color='black',alpha=.5,label='obstacle path')
 ax.set(title=label,xlim=(-3.2,4.1),ylim=(-2,5),xlabel='x (m)');ax.set_aspect('equal');ax.grid(alpha=.15)
 if ax.lines:ax.legend(fontsize=7,loc='best')
 else:ax.text(.5,.5,'No valid trajectory',transform=ax.transAxes,ha='center')
axes[0].set_ylabel('y (m)');fig.suptitle('OFAT trajectories — completed encounters; failed launches retained in data');fig.savefig(OUT/'figures/fig1_ofat_trajectories.png',dpi=170);plt.close(fig)
metrics=[('min_circle_gap_m','Cylinder gap (m)'),('arrival_s','Arrival time (s)'),('low_speed_duration_s','Low speed (s)'),('raw_slsqp_success_fraction','SLSQP success'),('goal_share','Goal cost share'),('control_share','Control cost share'),('risk_share','Risk cost share'),('slack_share','Slack cost share')]
fig,axes=plt.subplots(len(metrics),5,figsize=(18,19),layout='constrained')
for j,(key,label,names) in enumerate(groups):
 rr=sorted((lookup[n] for n in names),key=lambda r:r[key]);x=[r[key] for r in rr]
 for i,(metric,title) in enumerate(metrics):
  ax=axes[i,j];
  if key != 'speed': ax.set_xscale('log')
  y=[r[metric] if r[metric] is not None else np.nan for r in rr];ax.plot(x,y,'o-',markersize=4);ax.set_xticks(x,[f'{v:g}' for v in x],rotation=35,fontsize=7);ax.grid(alpha=.2)
  if i==0:ax.axhline(.02,color='red',ls='--',lw=1);ax.set_title(label)
  if j==0:ax.set_ylabel(title)
fig.suptitle('OFAT sensitivity — missing points indicate unavailable measurements');fig.savefig(OUT/'figures/fig2_ofat_sensitivity_curves.png',dpi=150);plt.close(fig)
