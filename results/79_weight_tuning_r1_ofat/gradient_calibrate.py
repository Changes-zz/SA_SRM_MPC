from pathlib import Path
import json,csv,sys
import numpy as np
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT),str(ROOT/'sa_srm_mpc_ros'),str(ROOT/'results/73_horizon_comparison_v2_20261206')]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine,align_prediction
from integration.evaluation import rollout_sensitivities,batched_risk,required_clearance,CycleProblem
from posthoc_metrics import read_jsonl
from horizon_metrics import front
D=OUT/'trials/base_impaired_launch_recovery';metric=json.loads((D/'posthoc_metrics.json').read_text());record,_=read_jsonl(D/'recording.jsonl');trace,_=read_jsonl(D/'controller.jsonl');cpa=front(record,metric,'crossing').get('t_cpa_ros')
if cpa is None:raise RuntimeError('CPA unavailable')
reqs={r['plan_id']:r for r in trace if r.get('event')=='request' and 'plan_id' in r}; choices=[]
for r in trace:
 if r.get('event')!='result' or r.get('plan_id') not in reqs or len(r.get('predicted',[]))!=21:continue
 q=reqs[r['plan_id']]
 if q.get('obstacles') and isinstance(q.get('state_stamp'),(int,float)):
  choices.append((q,r))
if not choices:raise RuntimeError('No supported encounter requests')
selected=[]
for offset in (-2.5,-1.5,-.8,-.2):
 q,r=min(choices,key=lambda qr:abs(qr[0]['state_stamp']-(cpa+offset)))
 if q['plan_id'] not in [s[0]['plan_id'] for s in selected]:selected.append((q,r,'CPA%+.1fs'%offset))
for label,pred in [('slack_active',lambda r:r.get('costs',{}).get('slack',0)>1e-10),('slack_free',lambda r:r.get('costs',{}).get('slack',0)<=1e-10)]:
 available=[(q,r) for q,r in choices if pred(r) and q['plan_id'] not in [s[0]['plan_id'] for s in selected]]
 if available:
  q,r=min(available,key=lambda qr:abs(qr[0]['state_stamp']-cpa));selected.append((q,r,label))
engine=ShadowEngine(OUT/'mpc_roots/base_impaired/integration_config.yaml');cfg=engine.config;n=20;dt=.1
variants=json.loads((OUT/'preflight.json').read_text());variants=[e for e in variants if e['variant'] not in ('base_nominal','vmax_0p45','vmax_0p60')];rows=[]
for q,r,label in selected:
 state=np.array(q['state']); pred=np.array(r['predicted']); controls=np.column_stack((np.diff(pred[:,3])/dt,np.diff(pred[:,2])/dt));states,sens=rollout_sensitivities(state,controls,dt)
 if not np.allclose(states,pred,atol=2e-6):raise RuntimeError(f"Cannot reconstruct rollout for {q['plan_id']}")
 predictions=[align_prediction(o,q['state_stamp'],cfg,o['acceleration_std'],o['frame']) for o in q['obstacles']];context=engine.solver.prepare_context(predictions,np.random.default_rng(cfg['simulation']['sampling_seed']+q['plan_id'])); radii=np.array([o.get('radius',cfg['loss']['obstacle_radius']) for o in q['obstacles']]);
 gg=np.einsum('ni,nij->j',2*(states[1:,:2]-q['goal']),sens[1:,:2]);change=np.empty_like(controls);change[0]=controls[0]-q['previous'];change[1:]=np.diff(controls,axis=0); effort=2*controls*np.array(cfg['base'].cost['control_diagonal']);smooth=2*change*np.array(cfg['base'].cost['change_diagonal']);effort+=smooth;effort[:-1]-=smooth[1:];gc=effort.ravel();_,rg,_,_=batched_risk(states,context,cfg['loss'],radii);gr=np.einsum('ni,nij->j',rg,sens[1:]);clear=required_clearance(context,cfg,radii);delta=states[None,1:,:2]-context.mean_states[:,:,:2];dist=np.linalg.norm(delta,axis=-1);unit=np.divide(delta,dist[...,None],out=np.zeros_like(delta),where=dist[...,None]>0);slack=np.maximum(clear-dist,0);gs=-2*np.einsum('mn,mni,nik->k',slack,unit,sens[1:,:2]);static=np.asarray(q.get('static_obstacles',[]),float).reshape(-1,3)
 if len(static):
  delta=states[None,1:,:2]-static[:,None,:2];dist=np.linalg.norm(delta,axis=-1);unit=np.divide(delta,dist[...,None],out=np.zeros_like(delta),where=dist[...,None]>0);ss=np.maximum(cfg['loss']['robot_radius']+static[:,None,2]+cfg['safety']['d_min']+cfg['safety'].get('static_knot_margin',.005)-dist,0);gs-=2*np.einsum('mn,mni,nik->k',ss,unit,sens[1:,:2])
 problem=CycleProblem(state,q['goal'],q['previous'],context,cfg,static_obstacles=static,obstacle_radii=radii,condense_static=True,condense_dynamic=True); problem.dynamic_floor=np.zeros_like(clear);problem.static_floor=np.zeros((len(static),n)); actual=problem.evaluate(controls.ravel())['gradient']; expected=gg+gc+cfg['risk']['weight']*gr+cfg['safety']['slack_weight']*gs
 if not np.allclose(actual,expected,rtol=1e-9,atol=1e-9):raise RuntimeError('Component gradients do not sum to CycleProblem analytic gradient')
 for e in variants:
  p=e['parameters'];norms=np.array([np.linalg.norm(gg*p['goal']),np.linalg.norm(gc*p['control']),np.linalg.norm(gr*p['risk']),np.linalg.norm(gs*p['slack'])]);den=norms.sum();row=dict(frame=label,plan_id=q['plan_id'],request_ros=q['state_stamp'],cpa_ros=cpa,delta_cpa_s=q['state_stamp']-cpa,variant=e['variant'],baseline_slack_cost=r.get('costs',{}).get('slack'),monte_carlo_seed=cfg['simulation']['sampling_seed']+q['plan_id']);row.update({k:float(v) for k,v in zip(('goal_gradient_norm','control_gradient_norm','risk_gradient_norm','slack_gradient_norm'),norms)});row.update({k:float(v/den) if den else None for k,v in zip(('goal_gradient_share','control_gradient_share','risk_gradient_share','slack_gradient_share'),norms)});rows.append(row)
(OUT/'gradient_calibration.json').write_text(json.dumps({'status':'completed','method':'Exact analytic control derivatives at reconstructed recorded full predicted rollout; condensed dynamic and static slack; original plan-specific MC seed and samples fixed per frame across weights. Shares are norm / sum of norms, not a decomposition of total norm.','frames':len(selected),'rows':rows},indent=2,allow_nan=False)+'\n')
with (OUT/'gradient_calibration.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
print('frames',len(selected),'rows',len(rows),'slack labels',[r['baseline_slack_cost'] for r in rows[::len(variants)]])
