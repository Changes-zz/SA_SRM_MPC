from pathlib import Path
import copy, json, math, sys
import yaml
ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
sys.path[:0] = [str(ROOT / 'sa_srm_mpc_ros'), str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine
base = dict(goal=1., control=1., risk=2., slack=5000., speed=.28)
changes = [('base_nominal',{}),('base_impaired',{}),('goal_0p1',{'goal':.1}),('goal_0p3',{'goal':.3}),('goal_3p0',{'goal':3.}),('goal_10p0',{'goal':10.}),('ctrl_10x',{'control':10.}),('ctrl_50x',{'control':50.}),('ctrl_200x',{'control':200.}),('slack_200',{'slack':200.}),('slack_1000',{'slack':1000.}),('slack_20000',{'slack':20000.}),('risk_10',{'risk':10.}),('risk_30',{'risk':30.}),('vmax_0p45',{'speed':.45}),('vmax_0p60',{'speed':.60})]
config = yaml.safe_load((ROOT/'config.yaml').read_text())
integration = yaml.safe_load((ROOT/'integration_config.yaml').read_text())
records=[]
for name,delta in changes:
    p=base|delta
    dest=OUT/'mpc_roots'/name
    dest.mkdir(parents=True,exist_ok=True)
    for part in ('mpc','prediction','risk','integration','environment','settings.py'):
        link=dest/part
        if not link.exists(): link.symlink_to(ROOT/part, target_is_directory=part!='settings.py')
        assert link.resolve()==(ROOT/part).resolve()
    c=copy.deepcopy(config); i=copy.deepcopy(integration)
    c['cost']['goal_weight']=p['goal']
    for field in ('control_diagonal','change_diagonal'):
        c['cost'][field]=[x*p['control'] for x in config['cost'][field]]
    i['risk']['weight']=p['risk']; i['safety']['slack_weight']=p['slack']
    (dest/'config.yaml').write_text(yaml.safe_dump(c,sort_keys=False))
    (dest/'integration_config.yaml').write_text(yaml.safe_dump(i,sort_keys=False))
    engine=ShadowEngine(dest/'integration_config.yaml'); cfg=engine.config
    assert cfg['base'].cost['goal_weight']==p['goal']
    assert cfg['base'].cost['control_diagonal']==c['cost']['control_diagonal']
    assert cfg['base'].cost['change_diagonal']==c['cost']['change_diagonal']
    assert cfg['risk']['weight']==p['risk'] and cfg['safety']['slack_weight']==p['slack']
    req=dict(state=[0.,-1.,math.pi/2,0.],goal=[0.,4.],previous=[0.,0.],speed_limit=p['speed'],stamp=0.,obstacles=[],seed=4401,static_obstacles=[])
    result=engine.solve(req)
    assert len(result['controls'])==20 and all(math.isfinite(v) for row in result['controls'] for v in row)
    records.append(dict(variant=name,parameters=p,solver_success=result['solver_success'],accepted=result['accepted'],status=result['status']))
    print(name, result['accepted'],result['solver_success'],flush=True)
(OUT/'preflight.json').write_text(json.dumps(records,indent=2)+'\n')
