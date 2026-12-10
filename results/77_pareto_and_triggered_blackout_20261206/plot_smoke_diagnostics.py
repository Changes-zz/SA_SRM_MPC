import json,re
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
O=Path(__file__).resolve().parent
fig,axes=plt.subplots(2,2,figsize=(12,7),sharex='col',constrained_layout=True)
for col,d in enumerate(sorted((O/'smoke_trials').glob('*'))):
 log=(d/'simulation.log').read_text();a=float(re.search(r'EXP77_TRIGGER scan_stamp=([\d.]+)',log).group(1));tr=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()];req={x['plan_id']:x for x in tr if x.get('event')=='request' and 'plan_id' in x};series={}
 for x in tr:
  if x.get('event')!='result' or not x.get('sigma') or x.get('plan_id') not in req:continue
  if not a-1<=x['ros']<=a+2:continue
  for i,o in enumerate(req[x['plan_id']].get('obstacles',[])):
   if i<len(x['sigma']) and i<len(x['theta']):series.setdefault(o['id'],[]).append((x['ros']-a,x['sigma'][i][-1],x['theta'][i][-1]))
 for tid,items in series.items():
  for row in range(2):axes[row,col].plot([x[0] for x in items],[x[row+1] for x in items],marker='.',label=tid)
 for ax in axes[:,col]:ax.axvspan(0,.55,color='grey',alpha=.2);ax.grid(alpha=.25)
 axes[0,col].set_title(d.name);axes[0,col].legend();axes[1,col].set_xlabel('Time from trigger (s)')
axes[0,0].set_ylabel('Forecast terminal σ (m)');axes[1,0].set_ylabel('Terminal θ');fig.suptitle('Smoke diagnostic: recapture creates a new track ID');(O/'figures').mkdir(exist_ok=True);fig.savefig(O/'figures/smoke_track_reassignment_diagnostic.png',dpi=200)
