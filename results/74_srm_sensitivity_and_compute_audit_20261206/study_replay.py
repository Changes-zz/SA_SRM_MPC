#!/usr/bin/env python3
"""Reproducible offline frozen-worker replay. Never starts ROS or Gazebo."""
import os,sys,json,csv,time,importlib.util
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1';os.environ['MKL_NUM_THREADS']='1';sys.dont_write_bytecode=True
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent;SRC=ROOT/'results/72_unbiased_srm_ablation_20261206'
sys.path.insert(0,str(ROOT))
import integration.solver, integration.evaluation, risk.monte_carlo
assert Path(integration.solver.__file__).resolve()==ROOT/'integration/solver.py'
spec=importlib.util.spec_from_file_location('replay70',ROOT/'results/70_deep_onset_and_gradient_audit_20261205/replay.py');rp=importlib.util.module_from_spec(spec);spec.loader.exec_module(rp);rp.directory=lambda name:SRC/'trials'/name
from integration.evaluation import rollout_sensitivities,batched_risk
BaseEngine=rp.ShadowEngine
class Engine(BaseEngine):
 weight=2.;variant='adaptive';samples=64
 def __init__(self,path):
  super().__init__(path);self.config['risk']['weight']=self.weight;self.config['risk'].pop('fixed_theta',None)
  if self.variant in ('theta0','theta5'):self.config['risk']['fixed_theta']=float(self.variant[-1])
  self.config['model']['sample_count']=self.samples
rp.ShadowEngine=Engine
rows=json.loads((SRC/'canonical_rows_all.json').read_text());cells=[x for x in rows if x['config_name']=='adaptive'];assert len(cells)==24

def select():
 allframes=[]
 for cell in sorted(cells,key=lambda x:x['trial_id']):
  name=cell['trial_id'];req,res,_=rp.load_trace(name);cpa=cell['cpa']['stamp_ros_s']; candidates=[q for i,q in req.items() if i in res and q['obstacles'] and len(res[i].get('predicted',[]))==21 and cpa-3<=q['state_stamp']<=cpa+.2]
  used=set()
  for off in [-2.8,-2.,-1.4,-.8,0.]:
   avail=[q for q in candidates if q['plan_id'] not in used]
   if not avail:raise ValueError('insufficient frames '+name)
   q=min(avail,key=lambda q:abs(q['state_stamp']-(cpa+off)));used.add(q['plan_id']);allframes.append((cell,q,res,off))
 return allframes

def capture(cell,q,res,variant='adaptive',weight=2.,samples=64,shared=None,solve=True):
 Engine.variant=variant;Engine.weight=weight;Engine.samples=samples;caps=[]
 q=dict(q);q['speed_limit']=q['effective_speed_limit']
 def run(cap):
  caps.append((cap['problem'],cap['x0'].copy()))
  return minimize(cap['fun'], shared if shared is not None else cap['x0'],**cap['kwargs'])
 t=time.perf_counter();c=rp.capture(cell['trial_id'],q,res,run=run if solve else None,cold=True,mode='original');elapsed=(time.perf_counter()-t)*1000
 if solve:
  if not caps:raise ValueError('no minimize')
  c['problem']=caps[0][0];c['initial_x']=caps[0][1];c['elapsed_ms']=elapsed
 return c

def component(p,x):
 v=p.evaluate(np.asarray(x));states,sens=rollout_sensitivities(p.state,v['controls'],p.config['base'].model['dt']);d=states[1:,:2]-p.goal
 gg=np.einsum('ni,nij->j',2*p.config['base'].cost['goal_weight']*d,sens[1:,:2]);u=v['controls'];changes=np.empty_like(u);changes[0]=u[0]-p.previous;changes[1:]=u[1:]-u[:-1];eff=2*u*p._control_diag;s=2*changes*p._change_diag;eff+=s;eff[:-1]-=s[1:];gc=eff.ravel()
 _,rgrad,_,_=batched_risk(states,p.context,p.config['loss'],p.obstacle_radii);gr=np.einsum('ni,nij->j',rgrad*p.config['risk']['weight'],sens[1:]);gt=v['gradient'][:2*p.n];gs=gt-gg-gc-gr
 ns=[float(np.linalg.norm(z)) for z in (gg,gc,gr,gs,gt)];return {'goal_cost':v['goal_cost'],'control_cost':v['control_cost'],'weighted_risk_cost':p.config['risk']['weight']*v['risk_cost'],'raw_risk_cost':v['risk_cost'],'slack_cost':v['slack_cost'],'total_cost':v['objective'],'grad_goal_norm':ns[0],'grad_control_norm':ns[1],'grad_weighted_risk_norm':ns[2],'grad_slack_norm':ns[3],'grad_total_norm':ns[4],'risk_grad_share':ns[2]/(sum(ns[:4])+1e-12)}

def result(cell,q,res,var,weight,samples,x0):
 c=capture(cell,q,res,var,weight,samples,x0);p=c['problem'];r=c['result'];u=np.asarray(r['controls']);s=np.asarray(r['states']);v=component(p,u.ravel());initial=component(p,x0)
 clear=float(np.min(np.linalg.norm(s[None,1:,:2]-p.context.mean_states[:,:,:2],axis=-1)-p.config['loss']['robot_radius']-p.obstacle_radii[:,None]))
 return {'variant':var,'weight':weight,'samples':samples,'seed':20261032+q['plan_id'],'initial':initial,'solution':v,'u0':u[0].tolist(),'end':s[-1,:2].tolist(),'path':s[:,:2].tolist(),'solver_success':r['solver_success'],'accepted':r['accepted'],'status':r['status'],'status8_retry':'status8_scaled_retry' in r['message'],'solve_ms':c['elapsed_ms'],'clearance_m':clear,'fallback_reason':r['fallback_reason']}

def ident(cell,q,off):return {'trial_id':cell['trial_id'],'scenario':cell['scenario'],'group':cell['group'],'plan_id':q['plan_id'],'offset_target_s':off,'relative_cpa_s':q['state_stamp']-cell['cpa']['stamp_ros_s']}

def writejsonl(path,rows):
 with path.open('w') as f:
  for x in rows:f.write(json.dumps(x,allow_nan=False)+'\n');f.flush()

def run():
 frames=select();manifest=[];checks=[]
 for cell,q,res,off in frames:
  if len(checks)<15:
   c=capture(cell,q,res,solve=False);chk=rp.online_reference(c['problem'],res[q['plan_id']]);checks.append(dict(**ident(cell,q,off),**chk))
  manifest.append(dict(**ident(cell,q,off)))
 (OUT/'sample_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');(OUT/'replay_fidelity.json').write_text(json.dumps(checks,indent=2)+'\n')
 print('replay fidelity max cost/theta',max(x['max_cost_error'] for x in checks),max(x['max_theta_error'] for x in checks),flush=True)
 for phase in sys.argv[1:]:
  output=OUT/('study_'+phase+'_raw.jsonl');f=output.open('w')
  chosen=frames if phase=='a' else [x for x in frames if x[3] in (-2.,-.8)] if phase=='b' else [x for scenario in ('crossing','dual','mixed') for x in sorted([y for y in frames if y[0]['scenario']==scenario and (scenario!='dual' or len(y[1]['obstacles'])==2)],key=lambda y:(y[3],y[0]['trial_id']))[:20]]
  if phase=='d':
   cell,q,res,_=chosen[0]
   for _ in range(3):
    x0=capture(cell,q,res,solve=False)['x0'];result(cell,q,res,'adaptive',2.,64,x0)
  for idx,(cell,q,res,off) in enumerate(chosen):
   c=capture(cell,q,res,solve=False);x0=c['x0']; combinations=([(x,2. if x!='no_srm' else 0.,64) for x in ('adaptive','theta0','theta5','no_srm')] if phase=='a' else [(x,w,64) for w in (0.,2.,5.,10.,25.,50.,100.) for x in ('adaptive','theta0','theta5')] if phase=='b' else [('adaptive',2.,m) for m in (16,32,48,64)])
   for var,weight,m in combinations:
    row=dict(**ident(cell,q,off),**result(cell,q,res,var,weight,m,x0));f.write(json.dumps(row,allow_nan=False)+'\n');f.flush()
   print(phase,idx+1,'/',len(chosen),flush=True)
  f.close()
if __name__=='__main__':run()
