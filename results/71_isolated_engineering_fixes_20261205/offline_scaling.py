"""Exact Exp70 stored-input matrix, installed solver, original-unit guards."""
import sys
sys.dont_write_bytecode=True
from pathlib import Path
P=Path(__file__).resolve().parent
sys.path[:0]=[str(P),str(P/'experiment_src'),str(P.parents[1])]
import json,time,statistics
from unittest.mock import patch
import numpy as np
from scipy.optimize import minimize
import replay as R

def run():
 frames=json.loads((P.parent/'70_deep_onset_and_gradient_audit_20261205/status8_audit.json').read_text())['frames'];assert len(frames)==21
 histories={};traces={};records=[]
 for f in frames:
  name=f['trial']
  if name not in traces:
   q,rs,_=R.load_trace(name);traces[name]=(q,rs)
   end=max(z['plan_id'] for z in frames if z['trial']==name)-1
   histories[name]=R.history_to(name,q,rs,end)[0]
   print('history',name,len(histories[name]),flush=True)
 original_init=R.ShadowEngine.__init__
 for f in frames:
  name=f['trial'];i=f['plan_id'];q,rs=traces[name]
  saved=np.array(f['diagnostics'][0]['points']['x0']['x'])
  row=dict(trial=name,plan_id=i,online_status=f['online_status'],role=('recovery' if f['sample_role']=='post-trap comparison' else 'clean' if f['online_status']==0 else 'feasible_onset' if f['feasibility']['logged_path_passes_guard'] else 'infeasible'),runs={})
  for repeat in range(5):
   # Rotate order to reduce systematic CPU/cache ordering effects.
   modes=['none','fixed','auto'];modes=modes[repeat%3:]+modes[:repeat%3]
   for mode in modes:
    def init(engine,path):
     original_init(engine,path);engine.config['solver'].update(objective_scale_mode=mode,objective_scale_value=1000.,objective_scale_target=100.)
    metrics={}
    def solve(c):
     offset=float(np.max(abs(c['x0']-saved)))
     assert offset<1e-12,(name,i,offset)
     start=time.perf_counter();raw=minimize(c['fun'],saved.copy(),**c['kwargs']);wall=(time.perf_counter()-start)*1000
     p=c['problem'];v=p.evaluate(raw.x)
     guard_details = {}
     if not c['guarded_candidate'](raw.x,v):
      cfg=p.config
      gap=np.linalg.norm(v['states'][1,:2]-p.context.mean_states[:,0,:2],axis=-1)-cfg['loss']['robot_radius']-p.obstacle_radii
      guard_details=dict(static_segment_violation=float(R.solver.static_escape_violation(v['states'],p.static_obstacles,cfg['loss']['robot_radius'],cfg['safety']['d_min'],cfg['safety']['first_step_min_surface_gap'])),first_dynamic_gap_min=float(np.min(gap)),first_slack_max=float(np.max(v['slack'][:,0])),escape_better_than_braking=bool(R.solver.escape_better_than_braking(v['states'],c['brake_states'],p.context,p.clearance,cfg['loss']['robot_radius']+p.obstacle_radii,cfg['safety']['first_step_min_surface_gap'],cfg['base'].model['dt'])))
     metrics.update(raw_decision=raw.x.tolist(),guard_details=guard_details,status=int(raw.status),success=bool(raw.success),raw_guard=bool(c['guarded_candidate'](raw.x,v)),raw_violation=float(R.solver.IntegratedSolver._violation(v,c['base'],c['future_only'])),raw_objective=float(v['objective']),scale=float(c['scale']),scaled_ftol=float(c['scaled_ftol']),ftol_original=float(c['solve_ftol']),seed_offset=offset,wall_minimize_ms=wall,iterations=int(raw.nit),sample_hash=R.digest(p.context.samples))
     return raw
    start=time.perf_counter()
    with patch.object(R.ShadowEngine,'__init__',init):c=R.capture(name,q[i],rs,solve,mode='adaptive',history=histories[name])
    metrics.update(wall_total_ms=(time.perf_counter()-start)*1000,accepted=bool(c['result']['accepted']),returned_objective=float(c['result']['costs']['total']),returned_violation=float(c['result']['violation']))
    row['runs'].setdefault(mode,[]).append(metrics)
  for mode,runs in row['runs'].items():
   assert len({x['status'] for x in runs})==1
  records.append(row);R.dump('status8_before_after.json',dict(matrix_count=21,spec_count_label=19,repetitions=5,frames=records));print(name,i,row['role'],[(m,r[0]['status'],r[0]['raw_guard']) for m,r in row['runs'].items()],flush=True)
 summary={}
 for mode in ('fixed','auto'):
  onset=[r for r in records if r['role']=='feasible_onset'];clean=[r for r in records if r['role']=='clean'];bad=[r for r in records if r['role']=='infeasible']
  values=dict(onset_status8=sum(r['runs'][mode][0]['status']==8 for r in onset),onset_guard=sum(r['runs'][mode][0]['raw_guard'] and r['runs'][mode][0]['raw_violation']<=1e-6 for r in onset),clean_status0=sum(r['runs'][mode][0]['status']==0 for r in clean),infeasible_rejected=sum(not any(x['accepted'] for x in r['runs'][mode]) for r in bad))
  values['clean_objective_no_regression']=sum(r['runs'][mode][0]['raw_objective']<=r['runs']['none'][0]['raw_objective']+1e-8 for r in clean)
  values['clean_wall_no_regression']=sum(statistics.median(x['wall_total_ms'] for x in r['runs'][mode])<=statistics.median(x['wall_total_ms'] for x in r['runs']['none']) for r in clean)
  values['passed']=values==dict(onset_status8=0,onset_guard=8,clean_status0=10,infeasible_rejected=2,clean_objective_no_regression=10,clean_wall_no_regression=10)
  summary[mode]=values
 R.dump('scaling_gate_summary.json',summary);print(summary,flush=True)
 return summary
if __name__=='__main__':run()
