#!/usr/bin/env python3
"""User-specified final hard gates; acceptance is diagnostic only."""
import json,sys,hashlib
from pathlib import Path
from collections import Counter
from acceptance import split
from cap_metrics import recovery
r=Path(__file__).resolve().parents[1];repo=r.parents[1]
sys.path.insert(0,str(repo/'sa_srm_mpc_ros/tools'))
from assess_wall_suite import response

def read(p):return json.loads(p.read_text())
def assess(p):
 s=read(p/'summary.json');repeated=[];events=[];failed=[]
 if s['mode']=='motion' and not s['goal_reached']:failed.append('arrival')
 gaps=list(s['dynamic_gap_estimate_m'].values())+[s['minimum_wall_gap_estimate_m']]
 if not gaps or any(g is None or g<.02 for g in gaps):failed.append('clearance')
 if s['solve_p95_s'] is None or s['solve_p95_s']>=.15:failed.append('p95')
 if s['matched_nees_95_coverage'] is None or s['matched_nees_95_coverage']<.9:failed.append('nees95')
 diag=Counter()
 for line in (p/'recording.jsonl').read_text().splitlines():
  row=json.loads(line)
  if row.get('type')!='scene':continue
  diag['tentative_frame_samples']+=row.get('tentative_count',0)
  diag['tentative_discarded']+=len(row.get('tentative_discarded_ids',[]))
  diag['lost_reconciled']+=len(row.get('lost_reconciled_ids',[]))
  diag['lost_aged_out']+=len(row.get('lost_aged_out_ids',[]))
  if row.get('valid'):
   for key in ('static_capacity_omitted','dynamic_capacity_omitted'):
    diag[key]+=row.get('diagnostics',{}).get(key,0)
 if diag['static_capacity_omitted'] or diag['dynamic_capacity_omitted']:failed.append('capacity_omission')
 if s['scenario']=='occlusion':
  events=response(p,s);repeated=[e for e in events if e['is_reappearance'] and e['had_prior_active']]
  timeline=read(p/'occlusion_timeline.json')
  requests=[json.loads(line) for line in (p/'controller.jsonl').read_text().splitlines() if '"event": "request"' in line]
  for event in events:
   first=next((row for row in timeline if row['stamp']>=event['wall_reappearance_stamp'] and row['matched'] and row['status']=='active'),None)
   consumed=next((row['ros'] for row in requests if first is not None and row['ros']>=event['wall_reappearance_stamp'] and any(o['id']==first['track_id'] and o['stamp']>=first['stamp']-1e-9 for o in row.get('obstacles',[]))),None)
   event['controller_request_latency_s']=None if consumed is None else consumed-event['wall_reappearance_stamp']
   # Check the whole first second, including a new reduction after a base
   # cap at reveal. A pre-reveal recovery cannot hide a later tentative dip.
   actual=recovery(s['speed_limit_events'],event['wall_reappearance_stamp'])
   event['cap_recovery_latency_s']=actual['latency_s']
   event['cap_redropped_in_first_second']=actual['redropped']
  if s['mode']=='shadow' and len(repeated)<2:failed.append('insufficient_reappearance_evidence')
  for event in repeated:
   if event['active_latency_s'] is None or event['active_latency_s']>1.+1e-9:failed.append('reappearance_capture')
   if event['cap_recovery_latency_s'] is None or event['cap_recovery_latency_s']>1.+1e-9:failed.append('reappearance_recovery')
 transport=None;impair=read(p/'trial.json').get('scan_impairment',{})
 if impair.get('noise_std_m',0) or impair.get('delay_sim_s',0):
  for line in (p/'launch.log').read_text().splitlines():
   if 'SCAN_IMPAIRMENT ' in line:
    try:transport=json.loads(line.split('SCAN_IMPAIRMENT ',1)[1])
    except ValueError:pass
  if transport is None or transport.get('published',0)<50 or transport.get('dropped',0):failed.append('impairment_not_verified')
 return {'summary':s,'hard_failures':sorted(set(failed)),'hard_pass':not failed,'acceptance_split':split(p),
  'tracking_diagnostics':dict(diag),'occlusion_responses':events,'repeated_events':len(repeated),'scan_transport':transport}

out={'comparison':{}}
for n in (5,4):
 runs={}
 for name in ('restored_occlusion_shadow','noisy_shadow'):
  p=r/'comparison'/f'min{n}'/name
  if (p/'summary.json').exists():runs[name]=assess(p)
 out['comparison'][str(n)]=runs
for group,reps in [('final',3),('impaired',1)]:
 paths=sorted(p.parent for p in (r/group).glob('*/summary.json'))
 runs={p.name:assess(p) for p in paths};expected={f'{scene}_{i:02d}' for scene in ('crossing','dual','mixed','occlusion') for i in range(1,reps+1)}
 hashes=[read(p/'source_sha256.json') for p in paths];configs=[(p/'lidar_config.yaml').read_bytes() for p in paths];libs=[read(p/'trial.json')['detector_library_sha256'] for p in paths]
 out[group]={'runs':runs,'complete':set(runs)==expected,'count':len(runs),'all_hard_pass':set(runs)==expected and all(x['hard_pass'] for x in runs.values()),
 'source_consistent':bool(hashes) and all(h==hashes[0] for h in hashes),'config_consistent':bool(configs) and len(set(configs))==1,'library_consistent':bool(libs) and len(set(libs))==1}
(r/'assessment.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({g:{k:v for k,v in data.items() if k!='runs'} for g,data in out.items() if g!='comparison'},indent=2))
