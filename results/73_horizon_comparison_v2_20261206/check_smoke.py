from pathlib import Path
import json
OUT=Path(__file__).resolve().parent
receipt=OUT/'smoke_receipts.jsonl'
rows=[json.loads(x) for x in receipt.read_text().splitlines()] if receipt.exists() else []
variants=json.loads((OUT/'trials_manifest.json').read_text())['variants'];data=[]
for r in rows:
 d=OUT/'smoke_trials'/r['trial_id'];m=json.loads((d/'posthoc_metrics.json').read_text());trace=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()];record=[json.loads(x) for x in (d/'recording.jsonl').read_text().splitlines()];res=[x for x in trace if x.get('event')=='result'];live=[x for x in record if x.get('type')=='scene' and x.get('valid') and x.get('obstacles')];valid=[x for x in res if len(x.get('sigma',[])) and len(x.get('theta',[]))];errs=[]
 if r['outcome']!='goal_reached' or r['evaluation_exit']!=0 or r['posthoc_exit']!=0:errs.append('bad outcome/evaluator')
 if not live:errs.append('no live lidar dynamic scene')
 if not valid:errs.append('missing sigma/theta')
 if any(x.get('decision_variables')!=40 for x in res):errs.append('decision variables != 40')
 if not any(x.get('accepted') for x in res):errs.append('no accepted plans')
 first=m.get('first_request_ros');ticks=[x for x in trace if x.get('event')=='watchdog_tick' and first is not None and x['ros']>=first];rtf_active=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady'] else None
 if rtf_active is None or rtf_active<.99:errs.append('active RTF below 0.99 or missing')
 if m['validity']['errors']:errs.extend(m['validity']['errors'])
 data.append(dict(variant=r['variant'],errors=errs,rtf=m.get('rtf'),rtf_after_first_request=rtf_active,accepted=sum(bool(x.get('accepted')) for x in res),result_count=len(res),live_dynamic_scenes=len(live),telemetry_frames=len(valid)))
result={'passed':len(rows)==4 and {x['variant'] for x in rows}==set(variants) and all(not x['errors'] for x in data),'trials':data}
(OUT/'smoke_verification.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2));raise SystemExit(not result['passed'])
