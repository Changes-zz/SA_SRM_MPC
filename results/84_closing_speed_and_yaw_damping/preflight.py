from pathlib import Path
import copy, json, math, sys
import yaml
ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT / 'sa_srm_mpc_ros'), str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine
base = dict(goal=1., control=1., risk=2., slack=5000., speed=.28)
changes = [
('I1_vref025_k2', {'goal':3.,'v_ref':.25,'kappa':2.,'d_safe':.5,'R':[.1,.001],'D':[.2,.002]}),
('I1_vref025_k4_ds07', {'goal':3.,'v_ref':.25,'kappa':4.,'d_safe':.7,'R':[.1,.001],'D':[.2,.002]}),
('I2_Domega_0p2', {'goal':3.,'v_ref':1.,'kappa':1.,'d_safe':.5,'R':[.05,.002],'D':[.1,.2]}),
('I2_Domega_0p6', {'goal':3.,'v_ref':1.,'kappa':1.,'d_safe':.5,'R':[.05,.002],'D':[.1,.6]}),
('I12_combo_soft', {'goal':3.,'v_ref':.25,'kappa':2.,'d_safe':.65,'R':[.05,.002],'D':[.1,.2]}),
('I12_combo_strong', {'goal':3.,'v_ref':.25,'kappa':4.,'d_safe':.7,'R':[.05,.002],'D':[.1,.5]})]
config = yaml.safe_load((ROOT/'config.yaml').read_text())
integration = yaml.safe_load((ROOT/'integration_config.yaml').read_text())
records=[]
for name,delta in changes:
    p=base|delta
    dest=OUT/'mpc_roots'/name
    dest.mkdir(parents=True,exist_ok=True)
    for part in ('mpc','prediction','risk','integration','environment','sa_srm_mpc_gazebo','sa_srm_mpc_ros','settings.py'):
        link=dest/part
        if not link.exists(): link.symlink_to(ROOT/part, target_is_directory=part!='settings.py')
        assert link.resolve()==(ROOT/part).resolve()
    c=copy.deepcopy(config); i=copy.deepcopy(integration)
    c['cost']['goal_weight']=p['goal']
    for field in ('control_diagonal','change_diagonal'):
        c['cost'][field]=p['R' if field=='control_diagonal' else 'D']
    i['loss'].update({k:p[k] for k in ('v_ref','kappa','d_safe')})
    i['risk']['weight']=p['risk']; i['safety']['slack_weight']=p['slack']
    (dest/'config.yaml').write_text(yaml.safe_dump(c,sort_keys=False))
    (dest/'integration_config.yaml').write_text(yaml.safe_dump(i,sort_keys=False))
    assert c['model']['dt']==0.1 and c['model']['horizon']==20
    assert i['model']['dt']==0.1 and i['model']['horizon']==20 and i['model']['sample_count']==64
    engine=ShadowEngine(dest/'integration_config.yaml'); cfg=engine.config
    assert cfg['base'].cost['goal_weight']==p['goal']
    assert cfg['base'].cost['control_diagonal']==c['cost']['control_diagonal']
    assert cfg['base'].cost['change_diagonal']==c['cost']['change_diagonal']
    assert all(cfg['loss'][k]==p[k] for k in ('v_ref','kappa','d_safe'))
    assert cfg['risk']['weight']==p['risk'] and cfg['safety']['slack_weight']==p['slack']
    req=dict(state=[0.,-1.,math.pi/2,0.],goal=[0.,4.],previous=[0.,0.],speed_limit=p['speed'],stamp=0.,obstacles=[],seed=4401,static_obstacles=[])
    result=engine.solve(req)
    assert result['accepted'] and result['solver_success']
    assert len(result['controls'])==20 and all(math.isfinite(v) for row in result['controls'] for v in row)
    records.append(dict(variant=name,parameters=p,solver_success=result['solver_success'],accepted=result['accepted'],status=result['status']))
    print(name, result['accepted'],result['solver_success'],flush=True)
(OUT/'preflight.json').write_text(json.dumps(records,indent=2)+'\n')
