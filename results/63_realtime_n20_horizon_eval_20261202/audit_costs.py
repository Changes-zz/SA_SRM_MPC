"""Recompute logged Goal/Control using original audited functions for every result."""
from pathlib import Path
import importlib.util,json,sys
import yaml
from prepare import OUT,ROOT,save
sys.path.insert(0,str(ROOT/'results/62_crossing_horizon_sweep_20261202'))
from check_costs import check_frame,TOLERANCES
reports=[]
for d in sorted((OUT/'nominal').glob('*/*_01')):
 m=yaml.safe_load((d/'mpc_config.yaml').read_text());cfg=yaml.safe_load((d/'mpc_integration_config.yaml').read_text())
 events=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()];requests={};maximum=dict.fromkeys(TOLERANCES,0.);count=0
 for e in events:
  if e['event']=='request':requests[e['plan_id']]=e
  if e['event']=='result':
   errors=check_frame(e,requests[e['plan_id']],20,m['model']['dt'],m['cost'],cfg['risk']['weight']);count+=1
   for key,error in errors.items():
    maximum[key]=max(maximum[key],error)
    assert error<TOLERANCES[key],(str(d),e['plan_id'],key,error)
 reports.append(dict(trial=str(d.relative_to(OUT)),frames=count,maximum_errors=maximum))
save(OUT/'cost_recomputation.json',dict(trials=len(reports),total_frames=sum(r['frames'] for r in reports),
  tolerances=TOLERANCES,reports=reports))
print('Independent cost recomputation passed',sum(r['frames'] for r in reports),'result frames')
