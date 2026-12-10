from pathlib import Path
import ast,json,yaml,hashlib
P=Path(__file__).resolve().parent;B=P.parent/'67_statistical_eval_framework_20261204'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run():
 exact=['integration/evaluation.py','mpc/robot_dynamics.py','mpc/constraints.py']
 for f in exact:assert sha(P/'experiment_src'/f)==sha(B/'experiment_src'/f),f
 funcs=['dynamic_escape_floors','escape_better_than_braking','static_escape_violation']
 sources=[]
 for folder in [B/'experiment_src',P/'experiment_src']:
  source=(folder/'integration/solver.py').read_text();tree=ast.parse(source)
  sources.append({n.name:ast.dump(n,include_attributes=False) for n in tree.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef)) and n.name in funcs})
 assert sources[0]==sources[1]
 for name in ['integration_config.yaml','config.yaml','prediction_config.yaml']:
  old=yaml.safe_load((B/'configs/58_baseline'/name).read_text());new=yaml.safe_load((P/'configs/71_fixed'/name).read_text())
  if name=='integration_config.yaml':
   for key in ['objective_scale_mode','objective_scale_value','objective_scale_target']:new['solver'].pop(key, None)
  assert new==old,name
 old=yaml.safe_load((B/'configs/58_baseline/lidar_config.yaml').read_text());new=yaml.safe_load((P/'configs/71_fixed/lidar_config.yaml').read_text())
 for key in ['segment_spacing','max_static']:new['bridge'][key]=old['bridge'][key]
 assert new==old
 result=dict(passed=True,identical_evaluation_and_dynamics=exact,identical_safety_functions=funcs,relative_cost_weights_and_chance_parameters_unchanged=True)
 (P/'formula_integrity.json').write_text(json.dumps(result,indent=2)+'\n');return result
if __name__=='__main__':print(run())
