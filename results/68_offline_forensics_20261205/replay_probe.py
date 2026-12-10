#!/usr/bin/env python3
"""Cold-start recorded-request probe; not an online replay, and changes no source files."""
import json,sys,time
from pathlib import Path
P=Path(__file__).resolve().parent;B=P.parent/'67_statistical_eval_framework_20261204';ROOT=P.parents[1]
sys.path[:0]=[str(B/'experiment_src'),str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine
import integration.solver as solver
inc=json.loads((P/'incidents.json').read_text()); snapshots=[]
for c in inc:
 trial=B/'trials'/f"{c['scenario']}_seed{c['seed']:02d}_nominal"; req={}; res=[]
 for line in (trial/'controller.jsonl').open():
  x=json.loads(line)
  if x.get('event')=='request':req[x['plan_id']]=x
  if x.get('event')=='result' and x.get('plan_id') in req:res.append(x)
 # one near the incident and one budget event, if present; selection independent of replay outcomes
 near=[x for x in res if x.get('status')==8 and abs(x.get('ros',-1e3)-c['closest']['stamp'])<1]
 budget=[x for x in res if x.get('fallback_reason')=='static_solve_budget']
 chosen=[]
 if near:chosen.append(min(near,key=lambda x:abs(x['ros']-c['closest']['stamp'])))
 if budget:chosen.append(min(budget,key=lambda x:abs(x['ros']-c['closest']['stamp'])))
 for r in chosen:
  q=req[r['plan_id']]; snapshots.append((c,q,r))
clock=solver.perf_counter;out=[]
try:
 for c,q,r in snapshots:
  data=dict(state=q['state'],stamp=q['state_stamp'],goal=q['goal'],previous=q['previous'],speed_limit=q['speed_limit'],solve_budget=q['solve_budget'],static_obstacles=q['static_obstacles'],stamp_basis='lidar_scan',fixed_frame='world',expected_acceleration_std=0.4,obstacles=q['obstacles'],seed=20261032+q['plan_id'])
  cases=[]
  for mode in ('cold_timed','cold_unlimited_internal_budget'):
   solver.perf_counter=clock if mode=='cold_timed' else lambda:0.
   engine=ShadowEngine(B/'configs/58_baseline/integration_config.yaml');start=time.monotonic()
   try:
    value=engine.solve(data)
    cases.append(dict(mode=mode,wall_seconds=time.monotonic()-start,**{k:value[k] for k in ('accepted','solver_success','status','iterations','raw_violation','first_step_slack','fallback_reason','message','costs')}))
   except Exception as exc:cases.append(dict(mode=mode,error=repr(exc)))
  out.append(dict(scenario=c['scenario'],seed=c['seed'],plan_id=q['plan_id'],ros=q['ros'],original={k:r.get(k) for k in ('status','accepted','fallback_reason','iterations','warm_started')},cases=cases))
finally:solver.perf_counter=clock
(P/'cold_replay.json').write_text(json.dumps(out,indent=2,ensure_ascii=False));print('replayed',len(out),'snapshots')
