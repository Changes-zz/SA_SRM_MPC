"""Summarize and visualize the observed short-goal run; no rejected plan was executed."""
import collections, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

root=Path(__file__).resolve().parent
rows=[json.loads(line) for line in (root/'short_after_trace.jsonl').read_text().splitlines()]
results=[r for r in rows if r['event']=='result']
states=[r for r in rows if r['event']=='state']
ticks=[r for r in rows if r['event']=='tick']
def stats(xs):
    if not xs:return None
    return {'mean_ms':float(np.mean(xs)*1000),'p95_ms':float(np.percentile(xs,95)*1000),
            'p99_ms':float(np.percentile(xs,99)*1000),'count_over_100ms':sum(x>.1 for x in xs),'count':len(xs)}
summary={'events':dict(collections.Counter(x['event'] for x in rows)),
         'solve':stats([x['elapsed'] for x in results]),
         'request_to_result':stats([x['end_to_end'] for x in results]),
         'plan_expired_at_reception':sum(x['ros']>=x['expires'] for x in results),
         'accepted_results':sum(x['accepted'] for x in results),
         'max_command_speed_m_s':max(abs(x['v']) for x in ticks),
         'observed_tick_period':stats([b['steady']-a['steady'] for a,b in zip(ticks,ticks[1:])]),
         'note':'Prediction examples are rejected stale results; actual path is nearly stationary, not an executed closed loop.'}
(root/'short_after_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False))
fig,axes=plt.subplots(1,2,figsize=(11,4.5))
axes[0].plot([x['x'] for x in states],[x['y'] for x in states],label='Observed path',lw=2)
if results and results[-1]['predicted']:
    prediction=np.array(results[-1]['predicted']); axes[0].plot(prediction[:,0],prediction[:,1], '--', label='Rejected stale prediction')
axes[0].scatter([.2],[0],marker='x',label='Goal')
axes[0].set(xlabel='x (m)',ylabel='y (m)',title='Observed path and rejected prediction');axes[0].axis('equal');axes[0].legend(fontsize=8)
axes[1].plot([x['ros'] for x in results],[x['elapsed']*1000 for x in results],label='Stage 1 solve')
axes[1].plot([x['ros'] for x in results],[x['end_to_end']*1000 for x in results],label='Request to result')
axes[1].axhline(100,color='red',linestyle='--',label='100 ms budget')
axes[1].set(xlabel='ROS time (s)',ylabel='Time (ms)',title='Rejected result timing');axes[1].legend(fontsize=8)
fig.tight_layout();fig.savefig(root/'short_after_diagnostics.png',dpi=150)
print(json.dumps(summary,indent=2,ensure_ascii=False))
