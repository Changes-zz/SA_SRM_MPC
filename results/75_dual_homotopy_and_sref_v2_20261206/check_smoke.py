import json
from pathlib import Path
from horizon_metrics import compute
O=Path(__file__).resolve().parent;P=O.parent/'73_horizon_comparison_v2_20261206'
rows=[json.loads(x) for x in (O/'smoke_receipts.jsonl').read_text().splitlines()];data=[]
for r in rows:
 d=O/'smoke_trials'/r['trial_id'];m=json.loads((d/'posthoc_metrics.json').read_text());trace=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()];res=[x for x in trace if x.get('event')=='result'];errors=[]
 if r['outcome']!='goal_reached' or r['evaluation_exit'] or r['posthoc_exit']:errors.append('outcome or evaluator')
 errors+=m.get('validity',{}).get('errors',[])
 if not res or not any(x.get('accepted') for x in res):errors.append('no accepted results')
 if any(x.get('decision_variables')!=40 for x in res):errors.append('wrong decision dimension')
 ticks=[x for x in trace if x.get('event')=='watchdog_tick' and m.get('first_request_ros') is not None and x['ros']>=m['first_request_ros']]
 rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady'] else None
 if rtf is None or rtf<.99:errors.append('active RTF below 0.99 or missing')
 hm=compute(d)
 if not hm['telemetry_frames']:errors.append('no sigma/theta telemetry')
 hom=[x.get('homotopy') for x in res if isinstance(x.get('homotopy'),dict)]
 if r['variant']=='T2.0_dual_homotopy' and (not hom or not any(x.get('triggered') for x in hom)):errors.append('homotopy telemetry missing or untriggered')
 data.append({'variant':r['variant'],'errors':errors,'terminal_theta_saturation_pct':hm.get('theta_saturation_terminal_pct'),'homotopy_frames':len(hom),'homotopy_triggers':sum(bool(x.get('triggered')) for x in hom),'result_count':len(res),'rtf_after_first_request':rtf})
base=json.loads((P/'trial_metrics.json').read_text());b=next(x for x in base if x['scenario']=='crossing' and x['group']=='nominal' and x['seed_id']==0 and x['variant']=='T3.0_nu')
s=next(x for x in data if x['variant']=='T3.0_nu_sref075');s['matched_baseline_terminal_theta_pct']=b['theta_saturation_terminal_pct']
if s['terminal_theta_saturation_pct'] is None or s['terminal_theta_saturation_pct']>=b['theta_saturation_terminal_pct']:s['errors'].append('terminal saturation not reduced against matched baseline')
obj={'passed':len(rows)==2 and all(not x['errors'] for x in data),'trials':data};(O/'smoke_verification.json').write_text(json.dumps(obj,indent=2)+'\n');print(json.dumps(obj,indent=2));raise SystemExit(not obj['passed'])
