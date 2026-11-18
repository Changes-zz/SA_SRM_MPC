"""Analyze the stopped first attempt; no new simulation is run."""
import csv,json,math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out=Path(__file__).resolve().parents[1]/'d2_short'
rows=[json.loads(s) for s in (out/'trace.jsonl').read_text().splitlines()]
def csvrows(name):
    with (out/name).open() as f:return [{k:float(v) for k,v in x.items()} for x in csv.DictReader(f)]
odom=csvrows('odom.csv'); cmds=csvrows('cmd.csv'); results=[x for x in rows if x['event']=='result']
ticks=[x for x in rows if x['event']=='tick']; active=[x for x in ticks if x['v']!=0 or x['omega']!=0]
byid={x['plan_id']:x for x in results if x['accepted']}; t=np.array([x['stamp'] for x in odom]);pairs=[]
for tick in active:
    r=byid.get(tick['plan_id'])
    if not r or len(r['predicted'])<2:continue
    target=r['state_stamp']+.1;i=int(np.argmin(np.abs(t-target)))
    if abs(t[i]-target)>.02:continue
    actual=odom[i];pred=r['predicted'][1]
    yawerr=math.atan2(math.sin(actual['yaw']-pred[2]),math.cos(actual['yaw']-pred[2]))
    pairs.append({'plan_id':tick['plan_id'],'target_stamp':target,'actual_stamp':actual['stamp'],
      'x_error_m':actual['x']-pred[0], 'y_error_m':actual['y']-pred[1], 'yaw_error_rad':yawerr,
      'forward_speed_error_m_s':actual['forward_twist']-pred[3]})

def stats(values):
    a=np.asarray(values,dtype=float)
    return {'n':len(a),'mean':float(a.mean()) if len(a) else None,'p95':float(np.percentile(a,95)) if len(a) else None,
            'max':float(a.max()) if len(a) else None}
valid_res=[r for r in results if r.get('worker_started') is not None]
summary={'solver_s':stats([r['elapsed'] for r in results]),'submit_to_result_s':stats([r['end_to_end'] for r in results]),
 'num_results':len(results),'accepted':sum(r['accepted'] for r in results),
 'received_expired':sum(r['ros']>=r['expires'] for r in results),
 'first_step_position_error_m':stats([math.hypot(x['x_error_m'],x['y_error_m']) for x in pairs]),
 'first_step_yaw_abs_error_rad':stats([abs(x['yaw_error_rad']) for x in pairs]),
 'first_step_forward_speed_abs_error_m_s':stats([abs(x['forward_speed_error_m_s']) for x in pairs]),
 'first_step_comparison_note':'Prediction assumes its first control for full 0.1 s; R1 executor uses remaining time and may stop early; odometry nearest within 0.02 s.',
 'watchdog_stop_events':sum(r['event']=='watchdog_stop' for r in rows),
 'nonzero_ticks':len(active),'dropped_trace_events':next((r['dropped'] for r in rows if r['event']=='trace_end'),None)}
(out/'analysis.json').write_text(json.dumps(summary,indent=2));(out/'first_step_pairs.json').write_text(json.dumps(pairs,indent=2))
fig,ax=plt.subplots(1,3,figsize=(15,4.5))
ax[0].plot([x['x'] for x in odom],[x['y'] for x in odom],label='Observed',lw=2)
for i,r in enumerate([r for r in results if r['accepted']][::8]):
    p=np.array(r['predicted']);ax[0].plot(p[:,0],p[:,1],'--',alpha=.35,color='orange',label='Predicted horizon' if i==0 else None)
ax[0].scatter([.2],[0],marker='x',label='Goal');ax[0].set(xlabel='x (m)',ylabel='y (m)',title='Observed vs predictions');ax[0].axis('equal');ax[0].legend(fontsize=7)
start=odom[0]['steady'];ax[1].plot([x['steady']-start for x in odom],[x['forward_twist'] for x in odom],label='Measured forward velocity')
ax[1].step([x['steady']-start for x in cmds],[x['v'] for x in cmds],where='post',alpha=.7,label='Published velocity')
ax[1].set(xlabel='Steady time since first odom (s)',ylabel='m/s',title='Velocity and zero stops');ax[1].legend(fontsize=7)
ax[2].plot([x['steady']-start for x in results],[1000*x['elapsed'] for x in results],label='Solver')
ax[2].plot([x['steady']-start for x in results],[1000*x['end_to_end'] for x in results],label='Submit to reception')
ax[2].axhline(100,color='red',ls='--',label='Budget');ax[2].set(xlabel='Steady time since first odom (s)',ylabel='ms',title='Plan timing');ax[2].legend(fontsize=7)
fig.tight_layout();fig.savefig(out/'diagnostics.png',dpi=150);print(json.dumps(summary,indent=2))
