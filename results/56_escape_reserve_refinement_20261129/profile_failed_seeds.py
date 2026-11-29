from pathlib import Path
import sys,json,time,numpy as np,inspect
from unittest.mock import patch
sys.path[:0]=[str(Path.cwd()/'sa_srm_mpc_ros'),str(Path.cwd())]
from integration.settings import load_config
from integration.solver import IntegratedSolver,StaticSolveBudgetExceeded
from integration.evaluation import CycleProblem
from sa_srm_mpc_ros.srm_shadow import align_prediction
p=Path('results/55_escape_terminal_seeds_20261129/impaired/dual_01')
rows=[json.loads(x) for x in (p/'controller.jsonl').open()];reqs={r['plan_id']:r for r in rows if r.get('event')=='request'};res={r['plan_id']:r for r in rows if r.get('event')=='result'}
scenes=[json.loads(x) for x in (p/'recording.jsonl').open() if '"type": "scene"' in x];scenes=[s for s in scenes if s.get('valid')]
for pid in [165,170,175,183,190,198,199,257]:
 cfg=load_config();cfg['base'].limits['speed'][1]=.28
 q=reqs[pid];state=np.array(q['state']);pred=[align_prediction(o,q['state_stamp'],cfg,expected_acceleration_std=.4) for o in q['obstacles']];scene=min(scenes,key=lambda x:abs(x['stamp']-q['obstacles'][0]['stamp']));static=scene['static_obstacles'];solver=IntegratedSolver(cfg)
 old=res[pid-1]
 if old['solver_accepted']:
  path=np.array(old['predicted']);solver.seed_solver._last_controls=np.column_stack([np.diff(path[:,3]),np.diff(path[:,2])])/.1
 stats=[0.,0]
 original=CycleProblem.evaluate
 def profile(self,x):
  started=time.perf_counter();before=self.evaluations;v=original(self,x);stats[0]+=time.perf_counter()-started;stats[1]+=self.evaluations-before;return v
 start=time.perf_counter()
 def capture(fun,x0,**kwargs):
  print(pid,'time before SLSQP',round((time.perf_counter()-start)*1000,2),'full eval ms/count',round(stats[0]*1000,2),stats[1], 'actual elapsed',round(res[pid]['elapsed']*1000,2),flush=True)
  raise StaticSolveBudgetExceeded('profile')
 with patch.object(CycleProblem,'evaluate',profile),patch('integration.solver.minimize',side_effect=capture):
  result=solver.solve(state,q['goal'],q['previous'],pred,np.random.default_rng(cfg['simulation']['sampling_seed']+pid),static_obstacles=static,obstacle_radii=[o['radius'] for o in q['obstacles']],static_escape=True,allow_above_limit_initial=True,allow_negative_initial=True)
