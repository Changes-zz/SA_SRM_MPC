import json,re
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent
duration=json.loads((OUT/'tier2_manifest.json').read_text())['blackout']['blackout_duration_s']
checks=[]
for line in (OUT/'smoke_receipts.jsonl').read_text().splitlines():
 r=json.loads(line);d=OUT/'smoke_trials'/r['trial_id'];log=(d/'simulation.log').read_text();events=re.findall(r'EXP77_BLACKOUT active=(\d) scan_stamp=([\d.]+)',log);trigger=re.findall(r'EXP77_TRIGGER scan_stamp=([\d.]+) first_scan_stamp=([\d.]+) range_min=([\d.]+) points=(\d+)',log)
 errors=[];a=float(trigger[0][0]) if len(trigger)==1 else None
 if len(trigger)!=1 or [x[0] for x in events]!=['1','0']:errors.append('trigger/start/end missing or repeated')
 if a is not None and len(events)==2 and not (duration-1e-6<=float(events[1][1])-a<=duration+.15):errors.append('incorrect scan-quantized blackout length')
 post=json.loads((d/'posthoc_metrics.json').read_text());errors.extend(post['validity']['errors']);tr=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()];ticks=[x for x in tr if x.get('event')=='watchdog_tick' and x.get('ros',0)>=post.get('first_request_ros',1e9)];rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 else None
 if rtf is None or rtf<.99:errors.append('active RTF below 0.99')
 if r['evaluation_exit'] or r['posthoc_exit']:errors.append('evaluator failure')
 req={x['plan_id']:x for x in tr if x.get('event')=='request' and 'plan_id' in x};results=[x for x in tr if x.get('event')=='result' and x.get('theta') and x.get('sigma') and x.get('plan_id') in req];series={}
 if a is not None:
  for x in results:
   for i,o in enumerate(req[x['plan_id']].get('obstacles',[])):
    if i>=len(x['theta']) or i>=len(x['sigma']):continue
    t=x['ros'];status=o.get('status');phase='pre' if a-.8<=t<a and status=='active' else 'coast' if a<=t<a+duration+.15 and status=='coasting' else 'after' if a+duration<=t<a+1.5 and status=='active' else None
    if phase:series.setdefault(o['id'],{}).setdefault(phase,[]).append((x['sigma'][i][-1],x['theta'][i][-1]))
 records=[json.loads(x) for x in (d/'recording.jsonl').read_text().splitlines()];truths=[x for x in records if x.get('type')=='truth' and x.get('id')=='r3_a']; scenes=[x for x in records if x.get('type')=='scene' and x.get('valid')]; target=set()
 if a is not None:
  for frame in scenes:
   if not a-.8<=frame['stamp']<a+duration+.15 or not truths:continue
   truth=min(truths,key=lambda x:abs(x['stamp']-frame['stamp']))
   if abs(truth['stamp']-frame['stamp'])>.25:continue
   for o in frame.get('obstacles',[]):
    if np.linalg.norm(np.asarray(o['mean'][:2])-np.asarray(truth['position'][:2]))<.4:target.add(o['id'])
 verified=[]
 for tid,ph in series.items():
  if tid not in target:continue
  if len(ph.get('coast',[]))>=2 and ph.get('after'):
   ok=all(max(x[j] for x in ph['coast'])>ph['coast'][0][j] and min(x[j] for x in ph['after'])<max(x[j] for x in ph['coast']) for j in (0,1))
   if ok:verified.append(tid)
 if not verified:errors.append('no same-track live terminal sigma/theta rise and recovery')
 checks.append(dict(trial_id=r['trial_id'],passed=not errors,errors=errors,rtf_active=rtf,trigger=trigger,events=events,verified_tracks=verified,criterion='At least two directly logged same-target coasting results rise in sigma and theta, followed by lower active values on the same ID; target ID matched to truth before or during the blackout.',series=series))
result={'passed':len(checks)==2 and all(x['passed'] for x in checks),'checks':checks};(OUT/'smoke_verification.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));raise SystemExit(not result['passed'])
