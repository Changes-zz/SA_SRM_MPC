from pathlib import Path
import copy, json, math, sys
import yaml
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'sa_srm_mpc_ros'),str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine
from sa_srm_mpc_ros.core import Supervisor
# goal, yaw R, risk, slack, delta, d_min, d_safe, v_ref, kappa, mode, yaw limit, seed tolerance
variants={
'A1_ratio_base':(8,.05,.6,5000,.10,.10,.5,1,1,'status8_retry',1.5,1.2),
'A2_ratio_strong_yaw':(12,.10,.6,5000,.10,.10,.5,1,1,'auto',1.5,1.2),
'A3_ratio_s2k':(8,.06,.6,2000,.10,.10,.5,1,1,'auto',1.5,1.2),
'B1_bubble_only':(6,.04,1.5,2000,.30,.06,.65,.35,2,'auto',1.5,1.2),
'AB1_synergy_mid':(8,.06,.6,2000,.30,.06,.65,1,1,'auto',1.5,1.2),
'AB2_synergy_deep':(12,.10,.6,2000,.35,.06,.65,.35,2,'auto',1.5,1.2),
'ABC1_full_yaw2':(8,.06,.6,2000,.30,.06,.65,1,1,'auto',2,1.2),
'ABC2_full_strong':(12,.10,.8,2000,.30,.06,.65,.35,2,'auto',2,.8)}
config=yaml.safe_load((ROOT/'config.yaml').read_text()); integ=yaml.safe_load((ROOT/'integration_config.yaml').read_text()); records=[]
assert Supervisor(yaw_rate=(-2.,2.)).yaw_rate==(-2.,2.)
for name, values in variants.items():
 goal,r,risk,slack,delta,dmin,dsafe,vref,kappa,mode,yaw,tol=values
 p=dict(goal=goal,R=[.05,r],D=[.1,round(r*2,3)],risk=risk,slack=slack,delta=delta,d_min=dmin,d_safe=dsafe,v_ref=vref,kappa=kappa,mode=mode,yaw_rate=[-yaw,yaw],seed_heading_tolerance=tol)
 dest=OUT/'mpc_roots'/name;dest.mkdir(parents=True,exist_ok=True)
 for part in ('mpc','prediction','risk','integration','environment','sa_srm_mpc_gazebo','sa_srm_mpc_ros','settings.py'):
  link=dest/part
  if not link.exists():link.symlink_to(ROOT/part,target_is_directory=part!='settings.py')
  assert link.resolve()==(ROOT/part).resolve()
 c=copy.deepcopy(config);i=copy.deepcopy(integ)
 c['cost'].update(goal_weight=goal,control_diagonal=p['R'],change_diagonal=p['D']);c['limits']['yaw_rate']=p['yaw_rate'];c['solver']['seed_heading_tolerance']=tol
 i['risk']['weight']=risk;i['safety'].update(slack_weight=slack,delta=delta,d_min=dmin);i['loss'].update(d_safe=dsafe,v_ref=vref,kappa=kappa);i['solver']['objective_scale_mode']=mode
 (dest/'config.yaml').write_text(yaml.safe_dump(c,sort_keys=False));(dest/'integration_config.yaml').write_text(yaml.safe_dump(i,sort_keys=False))
 engine=ShadowEngine(dest/'integration_config.yaml');cfg=engine.config;base=cfg['base']
 assert base.cost['goal_weight']==goal and base.cost['control_diagonal']==p['R'] and base.cost['change_diagonal']==p['D']
 assert base.limits['yaw_rate']==p['yaw_rate'] and base.solver['seed_heading_tolerance']==tol
 assert all(cfg['risk'][k]==v for k,v in {'weight':risk}.items())
 assert all(cfg['safety'][k]==v for k,v in {'slack_weight':slack,'delta':delta,'d_min':dmin,'first_step_slack_limit':.02,'first_step_min_surface_gap':.02}.items())
 assert all(cfg['loss'][k]==v for k,v in {'d_safe':dsafe,'v_ref':vref,'kappa':kappa}.items()) and cfg['solver']['objective_scale_mode']==mode
 assert c['model']['dt']==i['model']['dt']==cfg['model']['dt']==.1 and c['model']['horizon']==i['model']['horizon']==cfg['model']['horizon']==20 and i['model']['sample_count']==cfg['model']['sample_count']==64 and base.limits['speed']==[0.,1.]
 result=engine.solve(dict(state=[0.,-1.,math.pi/2,0.],goal=[0.,4.],previous=[0.,0.],speed_limit=.28,stamp=0.,obstacles=[],seed=4401,static_obstacles=[]))
 assert result['accepted'] and result['solver_success'] and len(result['controls'])==20 and all(math.isfinite(v) for row in result['controls'] for v in row)
 records.append(dict(variant=name,parameters=p,solver_success=result['solver_success'],accepted=result['accepted'],status=result['status']));print(name,'passed',flush=True)
(OUT/'preflight.json').write_text(json.dumps(records,indent=2)+'\n')
