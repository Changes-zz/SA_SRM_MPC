"""Configuration, freshness, dimensionality, noise matrix and source isolation audit."""
from pathlib import Path
import hashlib,json,subprocess
import numpy as np
import yaml
from prepare import OUT,ROOT,SRC,REF,STAGE3,PROFILE,PROFILES,SCENES,save,sha,protected,source_hashes

def verify():
 errors=[];receipts=[]
 def check(ok,label):
  if not ok:errors.append(str(label))
 plan=json.loads((OUT/'acceptance_plan.json').read_text());matrix=plan['matrix']
 frozen=json.loads((OUT/'frozen_source_sha256.json').read_text())
 check(source_hashes()==frozen,'Frozen experiment source changed')
 check(protected()==json.loads((OUT/'protected_sha256.json').read_text()),'Protected main source changed')
 initial=json.loads((OUT/'initial_git_state.json').read_text())
 check(hashlib.sha256(subprocess.check_output(['git','diff','--binary'],cwd=ROOT)).hexdigest()==initial['tracked_diff_sha256'],'Existing tracked git diff changed')
 executions=[json.loads(x) for x in (OUT/'trial_execution.jsonl').open()]
 check(len(executions)==16,'Exactly16 complete execution receipts required')
 check({(x['group'],x['scene'],x['rep']) for x in executions}=={(x['group'],x['scene'],x['rep']) for x in matrix},'Matrix missing/duplicated cells')
 for cell in matrix:
  d=OUT/cell['group']/f'{cell["scene"]}_{cell["rep"]:02}';label=str(d.relative_to(OUT));ref=REF/cell['group']/d.name
  try:
   t=json.loads((d/'trial.json').read_text());old=json.loads((ref/'trial.json').read_text());cfg=OUT/'configs'/PROFILE;log=(d/'simulation.log').read_text()
   check(t['scan_impairment']==old['scan_impairment'],label+' scan mismatch vs58')
   check(t['post_goal_seconds']==old['post_goal_seconds'] and t['seconds_limit_wall']==old['seconds_limit_wall'],label+' duration mismatch vs58')
   check(t['speed_limit_mps']==old['speed_limit_mps']==.28,label+' speed limit')
   check(str(SRC/'sa_srm_mpc_ros/node.py') in log and str(SRC/'sa_srm_mpc_ros/lidar_obstacle_bridge.py') in log,label+' imported wrong code')
   check(json.loads((d/'source_sha256.json').read_text())==frozen,label+' source snapshot')
   for n in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
    check((cfg/n).read_bytes()==(d/('mpc_'+n)).read_bytes(),label+' copied '+n)
    model=yaml.safe_load((cfg/n).read_text())['model']
    check(model['horizon']==20 and model['dt']==.1 and model['dt_schedule']==PROFILES[PROFILE],label+' schedule')
   check(sha(cfg/'config.yaml') in log,label+' loaded config digest')
   bridge=yaml.safe_load((d/'lidar_config.yaml').read_text())['bridge']
   check(bridge['sample_period']==.1 and bridge['horizon']==20 and bridge['max_observation_age']==.3 and bridge['acceleration_std']==.4,label+' lidar freshness/q_acc')
   commands=json.loads((d/'commands.json').read_text())['commands'];launch=commands[1][1]
   for arg in (f'scan_noise_std:={cell["scan_noise_std"]}',f'scan_delay:={cell["scan_delay"]}',f'scan_seed:={cell["scan_seed"]}','solve_budget:=0.15','speed_limit:=0.28','gui:=false'):
    check(arg in launch,label+' launch argument '+arg)
   ev=[json.loads(x) for x in (d/'controller.jsonl').open()];end=[x for x in ev if x['event']=='trace_end']
   check(bool(end) and end[-1]['dropped']==0,label+' missing end/dropped trace')
   results=[x for x in ev if x['event']=='result'];req=[x for x in ev if x['event']=='request']
   check(bool(results) and all(x.get('decision_variables')==40 for x in results),label+' actual decision dimensions')
   check(bool(results) and all(len(x['controls'])==3 for x in results),label+' executable control prefix')
   check(all('static_obstacles' in x for x in req),label+' actual static inputs missing')
   check(all(abs(o['acceleration_std']-.4)<1e-12 for x in req for o in x['obstacles']),label+' actual q_acc')
   budgets=[x['solve_budget'] for x in req if x.get('solve_budget') is not None]
   check(bool(budgets) and max(budgets)<=.085+1e-12,label+' prediction solve cap')
   durations=[]
   for line in (d/'recording.jsonl').open():
    x=json.loads(line)
    if x['type']=='lease' and len(x['data'])>=9 and (x['data'][7]!=0 or x['data'][8]!=0):durations.append(x['data'][6]-x['data'][5])
   leaseerr=float(np.max(np.abs(np.asarray(durations)-.1))) if durations else None
   check(leaseerr is not None and leaseerr<1e-10,label+' lease')
   period=np.diff([x['ros'] for x in ev if x['event']=='tick']);period=period[period>0]
   tick=float(np.median(period)) if len(period) else None
   check(tick is not None and abs(tick-.05)<.01,label+' tick interval')
   receipts.append(dict(trial=label,result_frames=len(results),decision_variables=40,controls=3,hold_s=sum(t['dt_schedule'][:3]),
    scan_matches58=True,lease_max_abs_error_s=leaseerr,tick_median_s=tick,max_request_budget_s=max(budgets) if budgets else None,
    trace_dropped=end[-1]['dropped'] if end else None,controller_sha256=sha(d/'controller.jsonl'),recording_sha256=sha(d/'recording.jsonl')))
  except (OSError,KeyError,ValueError,IndexError) as exc:errors.append(label+': '+str(exc))
 stage3=json.loads((STAGE3/'frozen_source_sha256.json').read_text())
 changes=[name for name,digest in stage3.items() if sha(SRC/name)!=digest]
 check(changes==['sa_srm_mpc_ros/node.py'],'Additional source differences vs stage3')
 # Check exact one-field instrumentation change, not just the filename.
 a=(STAGE3/'experiment_src/sa_srm_mpc_ros/node.py').read_text();b=(SRC/'sa_srm_mpc_ros/node.py').read_text()
 check(b.replace('static_obstacles=static_obstacles, dynamic_count=len(obstacles)','dynamic_count=len(obstacles)')==a,'Non-telemetry controller change')
 # Hash all reference metadata and raw traces; historical runs remain read-only.
 refs={}
 for cell in matrix:
  d=REF/cell['group']/f'{cell["scene"]}_{cell["rep"]:02}'
  for name in ('summary.json','trial.json','controller.jsonl','recording.jsonl'):
   refs[str((d/name).relative_to(ROOT))]=sha(d/name)
 reference_file=OUT/'reference58_sha256.json'
 if reference_file.exists():check(json.loads(reference_file.read_text())==refs,'Historical58 files changed')
 else:save(reference_file,refs)
 paused=OUT/'interrupted_user_pause/nominal/mixed_03'
 pause_receipt=dict(reason='Explicit user pause and resume',result_frames=sum(json.loads(x)['event']=='result' for x in (paused/'controller.jsonl').open()),
  controller_sha256=sha(paused/'controller.jsonl'),recording_sha256=sha(paused/'recording.jsonl'),excluded_from_acceptance=True)
 save(OUT/'interrupted_attempt.json',pause_receipt)
 result=dict(passed=not errors,complete_trials=len(receipts),expected_trials=16,protected_file_count=len(protected()),
  frozen_source_files=len(frozen),main_tracked_diff_unchanged=not any('git diff' in e for e in errors),
  source_changes_vs_stage3=changes,receipts=receipts,errors=errors,user_pause=pause_receipt)
 save(OUT/'verification.json',result);save(OUT/'source_audit.json',dict(passed=not errors,errors=errors,protected_changed=[],
  frozen_sources=frozen,reference58_sha256=refs,source_comparison='Only actual static inputs added to request trace; frozen stage3 solver/control code identical'))
 print('Stage4 integrity:',result['passed'],'complete',len(receipts),'errors',errors);return result
if __name__=='__main__':
 import sys
 sys.exit(0 if verify()['passed'] else 1)
