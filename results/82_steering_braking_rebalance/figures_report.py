from pathlib import Path
import csv,json,math,sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent;OLD=ROOT/'results/81_weight_tuning_r3_cross_scene'
sys.path[:0]=[str(ROOT/'results/73_horizon_comparison_v2_20261206'),str(ROOT/'sa_srm_mpc_ros/tools')]
from posthoc_metrics import read_jsonl
from evaluate_wall_smoke import occupied_boxes
rows=json.loads((OUT/'trial_metrics.json').read_text()); old=json.loads((OLD/'trial_metrics.json').read_text()); selection=json.loads((OUT/'selection.json').read_text()); winner=selection['winner']
(OUT/'figures').mkdir(exist_ok=True)
names=[e['variant'] for e in json.loads((OUT/'preflight.json').read_text())]; colors=dict(zip(names,plt.cm.tab10.colors));fig,axes=plt.subplots(1,3,figsize=(18,6),layout='constrained')
for n in names:
 rr=[r for r in rows if r['variant']==n and r['scenario']=='crossing' and r['condition']=='impaired']
 if not rr:continue
 r=rr[0];d=OUT/'trials'/r['attempt']; rec,_=read_jsonl(d/'recording.jsonl');m=json.loads((d/'posthoc_metrics.json').read_text()); start=m['first_request_ros'];od=[x for x in rec if x.get('type')=='odom' and x['stamp']>=start and (m['goal_stamp_ros'] is None or x['stamp']<=m['goal_stamp_ros'])];
 if not od:continue
 xy=np.array([x['position'][:2] for x in od]);t=np.array([x['stamp']-start for x in od]);yaw=np.array([math.degrees(math.atan2(math.sin(x['yaw']-math.pi/2),math.cos(x['yaw']-math.pi/2))) for x in od]);v=np.array([math.hypot(*x['velocity'][:2]) for x in od]);label=n+(' (unsafe)' if r['safe_arrival'] is not True else '')
 axes[0].plot(xy[:,0],xy[:,1],label=label,color=colors[n],lw=1.6);yaw[np.r_[False,np.abs(np.diff(yaw))>180]]=np.nan;axes[1].plot(t,yaw,label=label,color=colors[n]);axes[2].plot(t,v,label=label,color=colors[n])
 if n==names[0]:
  for oid in sorted({x['id'] for x in rec if x.get('type')=='truth' and x.get('id')}):
   pts=np.array([x['position'][:2] for x in rec if x.get('type')=='truth' and x.get('id')==oid]);
   if len(pts):axes[0].plot(pts[:,0],pts[:,1],':',color='black',label='obstacle truth path',alpha=.6)
axes[0].set(xlim=(-.45,.35),ylim=(-1,2.5),xlabel='x (m)',ylabel='y (m)',title='Encounter trajectory');axes[1].set(xlim=(0,15),xlabel='Time since first request (s)',ylabel='Wrapped yaw − 90° (deg)',title='Heading excursion');axes[2].set(xlim=(0,15),xlabel='Time since first request (s)',ylabel='Speed (m/s)',title='Speed');axes[0].set_aspect('equal')
for ax in axes:ax.grid(alpha=.25)
axes[1].axhline(0,color='gray',lw=.7);axes[2].axhline(.2,color='gray',lw=.7,ls='--');axes[1].legend(fontsize=8);fig.suptitle('Crossing, impaired scan');fig.savefig(OUT/'figures/fig1_crossing_nose_whip_comparison.png',dpi=160);plt.close(fig)
if winner:
 boxes=occupied_boxes(np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int));fig,axes=plt.subplots(4,2,figsize=(12,20),sharex=True,sharey=True,layout='constrained')
 for i,scene in enumerate(('crossing','dual','mixed','occlusion')):
  for j,condition in enumerate(('nominal','impaired')):
   ax=axes[i,j]
   for x1,y1,x2,y2 in boxes:
    if -4<x1<4 and -3<y1<6:ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,color='0.87',zorder=0))
   for n,c in [('C1_g3','#df8021'),('C5_g6_s2000','#a34591'),(winner,'#16865a')]:
    source,base=(rows,OUT) if n==winner else (old,OLD);rr=[r for r in source if r['variant']==n and r['scenario']==scene and r['condition']==condition]
    if not rr:continue
    r=rr[0];rec,_=read_jsonl(base/'trials'/r['attempt']/'recording.jsonl');od=[x for x in rec if x.get('type')=='odom'];xy=np.array([x['position'][:2] for x in od]);safe=r['safe_arrival'] is True
    if len(xy):ax.plot(xy[:,0],xy[:,1],color=c,ls='-' if safe else '--',label=n+(' ('+str(r['outcome'])+')' if not safe else ''));ax.scatter(*xy[-1],marker='o' if safe else 'x',color=c,s=30)
    if n==winner:
     for oid in sorted({x['id'] for x in rec if x.get('type')=='truth' and x.get('id')}):
      pts=np.array([x['position'][:2] for x in rec if x.get('type')=='truth' and x.get('id')==oid]);
      if len(pts):ax.plot(pts[:,0],pts[:,1],':',color='black',alpha=.55,lw=1)
   ax.set(title=f'{scene} · {condition}',xlim=(-3.2,4.1),ylim=(-2,5),xlabel='x (m)',ylabel='y (m)');ax.set_aspect('equal');ax.grid(alpha=.15);ax.legend(fontsize=7,loc='lower right')
 fig.suptitle('Cross-scene trajectories; dotted black = obstacle truth');fig.savefig(OUT/'figures/fig2_winner_cross_scene.png',dpi=160);plt.close(fig)
