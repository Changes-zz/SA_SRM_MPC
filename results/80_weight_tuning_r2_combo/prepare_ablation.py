from pathlib import Path
import copy,json,math,sys,yaml
ROOT=Path(__file__).resolve().parents[2];OUT=Path(__file__).resolve().parent
sys.path[:0]=[str(ROOT/'sa_srm_mpc_ros'),str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine
winner=json.loads((OUT/'ranking.json').read_text())['ranking'][0]['variant']; entries=json.loads((OUT/'preflight.json').read_text()); src=next(e for e in entries if e['variant']==winner); p=src['parameters']|{'risk':0.};name=winner+'_no_srm'; dest=OUT/'mpc_roots'/name;dest.mkdir()
for item in ('mpc','prediction','risk','integration','environment','sa_srm_mpc_gazebo','sa_srm_mpc_ros','settings.py'):
 (dest/item).symlink_to(ROOT/item,target_is_directory=item!='settings.py')
(dest/'config.yaml').write_bytes((OUT/'mpc_roots'/winner/'config.yaml').read_bytes());integration=yaml.safe_load((OUT/'mpc_roots'/winner/'integration_config.yaml').read_text());integration['risk']['weight']=0.;(dest/'integration_config.yaml').write_text(yaml.safe_dump(integration,sort_keys=False))
engine=ShadowEngine(dest/'integration_config.yaml');cfg=engine.config
assert cfg['base'].cost['goal_weight']==p['goal'] and cfg['risk']['weight']==0 and cfg['safety']['slack_weight']==p['slack']
req=dict(state=[0.,-1.,math.pi/2,0.],goal=[0.,4.],previous=[0.,0.],speed_limit=p['speed'],stamp=0.,obstacles=[],seed=4401,static_obstacles=[])
r=engine.solve(req);assert len(r['controls'])==20 and all(math.isfinite(v) for row in r['controls'] for v in row)
entries.append(dict(variant=name,parameters=p,solver_success=r['solver_success'],accepted=r['accepted'],status=r['status']))
(OUT/'preflight.json').write_text(json.dumps(entries,indent=2)+'\n');print(name,r['accepted'],r['solver_success'])
