import json,re
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent
receipt=OUT/'smoke_receipts.jsonl'
errors=[]; warnings=[]; diagnostics=[]
if not receipt.exists():errors.append('missing smoke receipt')
else:
 r=json.loads(receipt.read_text().splitlines()[0]);d=OUT/'smoke_trials'/r['trial_id']
 for key in ('evaluation_exit','posthoc_exit'):
  if r[key]!=0:errors.append(f'{key}: {r[key]}')
 post=json.loads((d/'posthoc_metrics.json').read_text());errors.extend(post['validity']['errors'])
 log=(d/'simulation.log').read_text();events=re.findall(r'EXP76_BLACKOUT active=(\d) scan_stamp=([\d.]+) first_scan_stamp=([\d.]+)',log)
 if [x[0] for x in events]!=['1','0','1','0']:errors.append('missing two pulse start/end events')
 base=float(events[0][2]) if events else None
 records=[json.loads(x) for x in (d/'recording.jsonl').read_text().splitlines()]
 scenes=[x for x in records if x.get('type')=='scene' and x.get('valid')]
 traces=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()]
 results=[x for x in traces if x.get('event')=='result' and x.get('theta')]
 requests={x['plan_id']:x for x in traces if x.get('event')=='request' and 'plan_id' in x}
 if not results: errors.append('missing controller theta')
 warnings.append('Frozen controller does not log full sigma; tracker covariance is directly observed in scene records.')
 if base is not None:
  for start in (9.5,10.5):
   a,b=base+start,base+start+.55
   before=[(o['id'],x['stamp'],o) for x in scenes if a-.6<=x['stamp']<a for o in x.get('obstacles',[]) if o.get('status')=='active']
   coast=[(o['id'],x['stamp'],o) for x in scenes if a<=x['stamp']<b+.1 for o in x.get('obstacles',[]) if o.get('status')=='coasting']
   after=[(o['id'],x['stamp'],o) for x in scenes if b<=x['stamp']<b+1 for o in x.get('obstacles',[]) if o.get('status')=='active']
   common=set(x[0] for x in before)&set(x[0] for x in coast)&set(x[0] for x in after)
   if not common:warnings.append(f'pulse {start}: no same-id active/coast/active track')
   row={'start':start,'same_track_ids':sorted(common),'before_count':len(before),'coast_count':len(coast),'after_count':len(after)}
   if common:
    tid=sorted(common)[0]
    def sigma(item):return float(np.sqrt(np.linalg.eigvalsh(np.array(item[2]['covariance'])[:2,:2])[-1]))
    pre=[sigma(x) for x in before if x[0]==tid];during=[sigma(x) for x in coast if x[0]==tid];postv=[sigma(x) for x in after if x[0]==tid]
    row.update(sigma_before=float(np.median(pre)),sigma_coast_max=max(during),sigma_after_min=min(postv))
    tpre=[];tcoast=[];tpost=[]
    for x in results:
     req=requests.get(x['plan_id'],{});obs=req.get('obstacles',[])
     for index,o in enumerate(obs):
      if o.get('id') != tid or index>=len(x['theta']):continue
      value=x['theta'][index][-1]
      if a-.6<=x['ros']<a and o.get('status')=='active':tpre.append(value)
      if a<=x['ros']<b+.15 and o.get('status')=='coasting':tcoast.append(value)
      if b<=x['ros']<b+1 and o.get('status')=='active':tpost.append(value)
    valid=bool(pre and during and postv and tpre and tcoast and tpost and max(during)>np.median(pre) and min(postv)<max(during) and max(tcoast)>np.median(tpre) and min(tpost)<max(tcoast))
    row.update(theta_before=float(np.median(tpre)) if tpre else None,theta_coast_max=max(tcoast) if tcoast else None,theta_after_min=min(tpost) if tpost else None,verified_transition=valid)
    if not valid:warnings.append(f'pulse {start}: covariance/theta rise and recovery not demonstrated')
   diagnostics.append(row)
  if not any(x.get('verified_transition') for x in diagnostics):errors.append('no pulse showed same-track covariance and theta rise and recovery')
 ticks=[x for x in traces if x.get('event')=='watchdog_tick' and x.get('ros',0)>=post.get('first_request_ros',1e9)]
 rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 else None
 if rtf is None or rtf<.99: errors.append(f'active RTF {rtf}')
result={'passed':not errors,'errors':errors,'warnings':warnings,'pulse_diagnostics':diagnostics,'rtf_active':locals().get('rtf'),'blackout_events':locals().get('events',[]),'qualification':'At least one pulse must show same-track tracker covariance and controller theta rise/recovery; both pulses are not guaranteed to mask the target.'}
(OUT/'smoke_verification.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));raise SystemExit(not result['passed'])
