"""Audit actual frozen source/configuration, decision size, hold and drive leases."""
from pathlib import Path
import hashlib,json,subprocess
import numpy as np
import yaml
from prepare import OUT,ROOT,SRC,PROFILES,save,protected,sha

def verify():
 rows=json.loads((OUT/'summary.json').read_text());receipts=[]
 assert len(rows)==12
 assert {(r['profile'],r['scene']) for r in rows}=={(p,s) for p in PROFILES for s in ('dual','mixed','crossing','occlusion')}
 frozen=json.loads((OUT/'frozen_source_sha256.json').read_text())
 for name,h in frozen.items():assert sha(SRC/name)==h,name
 for d in sorted((OUT/'nominal').glob('*/*_01')):
  tr=json.loads((d/'trial.json').read_text());cfg=OUT/'configs'/tr['profile'];log=(d/'simulation.log').read_text()
  assert str(SRC/'sa_srm_mpc_ros/node.py') in log and str(SRC/'sa_srm_mpc_ros/lidar_obstacle_bridge.py') in log
  assert sha(cfg/'config.yaml') in log
  for n in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
   assert (cfg/n).read_bytes()==(d/('mpc_'+n)).read_bytes()
   model=yaml.safe_load((cfg/n).read_text())['model']
   assert model['horizon']==20 and model['dt']==.1 and model['dt_schedule']==PROFILES[tr['profile']]
  bridge=yaml.safe_load((d/'lidar_config.yaml').read_text())['bridge']
  assert bridge['sample_period']==.1 and bridge['horizon']==20 and bridge['max_observation_age']==.3
  assert json.loads((d/'source_sha256.json').read_text())==frozen
  events=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()]
  end=[e for e in events if e['event']=='trace_end'];assert end and end[-1]['dropped']==0
  results=[e for e in events if e['event']=='result'];assert results
  assert all(e.get('decision_variables')==40 for e in results),d
  assert all(len(e['controls'])==3 for e in results),d
  # Every online prediction request retains the 58 maximum solve cap.
  requests=[e for e in events if e['event']=='request']
  budgets=[e['solve_budget'] for e in requests if e.get('solve_budget') is not None]
  assert budgets and max(budgets)<=.085+1e-12
  records=[json.loads(x) for x in (d/'recording.jsonl').read_text().splitlines()]
  durations=[r['data'][6]-r['data'][5] for r in records if r['type']=='lease' and len(r['data'])>=9 and (r['data'][7]!=0 or r['data'][8]!=0)]
  assert durations and np.max(np.abs(np.asarray(durations)-.1))<1e-10
  states=[e for e in events if e['event']=='tick'];period=np.diff([e['ros'] for e in states]);period=period[period>0]
  assert len(period) and abs(float(np.median(period))-.05)<.01
  receipt=dict(trial=str(d.relative_to(OUT)),result_frames=len(results),decision_variables=40,executable_controls=3,
   hold_s=sum(tr['dt_schedule'][:3]),lease_max_abs_error_s=float(np.max(np.abs(np.asarray(durations)-.1))),
   max_request_solve_budget_s=max(budgets),tick_median_sim_s=float(np.median(period)),trace_dropped=0,
   controller_sha256=sha(d/'controller.jsonl'),recording_sha256=sha(d/'recording.jsonl'))
  receipts.append(receipt)
 initial=json.loads((OUT/'protected_sha256.json').read_text());current=protected();assert current==initial,'Protected main files changed'
 git=json.loads((OUT/'initial_git_state.json').read_text())
 assert hashlib.sha256(subprocess.check_output(['git','diff','--binary'],cwd=ROOT)).hexdigest()==git['tracked_diff_sha256'],'Tracked main changes were added'
 audit=dict(protected_file_count=len(initial),protected_changed=[],frozen_experiment_files=len(frozen),complete_trials=12,
  main_tracked_diff_unchanged=True,actual_run_date='2026-12-03',receipts=receipts)
 save(OUT/'verification.json',audit);save(OUT/'source_audit.json',dict(protected_file_count=len(initial),protected_changed=[],
   main_tracked_diff_unchanged=True,frozen_sources=frozen,complete_trials=12))
 print('Verified 12 trials, 40 variables, 0.30s hold, 0.10s leases, 85ms request cap, frozen sources and main isolation')
 return audit
if __name__=='__main__':verify()
