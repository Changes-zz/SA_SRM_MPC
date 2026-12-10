"""Replay recorded crossing requests, with reconstructed prior controls and shared MC seeds."""
import json,sys,time
from pathlib import Path
import numpy as np
OUT=Path(__file__).resolve().parent; ROOT=OUT.parents[1]; SRC=ROOT/'results/73_horizon_comparison_v2_20261206'
sys.path[:0]=[str(OUT/'experiment_src'),str(ROOT)]
from sa_srm_mpc_ros.srm_shadow import ShadowEngine

def run(q, prior, active):
    engine=ShadowEngine(OUT/'configs/T2.0_u010/integration_config.yaml')
    engine.config['solver']['dual_homotopy_seed']=active
    if prior is not None:
        path=np.asarray(prior['predicted']); controls=np.diff(path[:,[3,2]],axis=0)/.1
        prefix=np.asarray(prior['controls']); controls[:len(prefix)]=prefix
        engine.solver.seed_solver._last_controls=controls
    req=dict(state=q['state'],stamp=q['state_stamp'],goal=q['goal'],previous=q['previous'],
             speed_limit=q['effective_speed_limit'],static_obstacles=q['static_obstacles'],
             obstacles=q['obstacles'],expected_acceleration_std=.4,seed=20261032+q['plan_id'],
             stamp_basis='lidar_scan',fixed_frame='world',solve_budget=q['solve_budget'])
    return engine.solve(req)

def main():
    manifest=json.loads((SRC/'trials_manifest.json').read_text())['entries']
    cells=[x for x in manifest if x['variant']=='T2.0_u010' and x['scenario']=='crossing']
    rows=[]
    for cell in cells:
        events=[json.loads(line) for line in (SRC/'trials'/cell['trial_id']/'controller.jsonl').open()]
        results={e['plan_id']:e for e in events if e['event']=='result'}
        choices=[]
        for q in events:
            if q['event']!='request' or q['plan_id'] not in results or not q['obstacles']:continue
            obs=q['obstacles'][0]; d=np.linalg.norm(np.asarray(q['state'][:2])-obs['mean'][:2]); speed=np.linalg.norm(obs['mean'][2:])
            if speed>=.08 and d<2.5:choices.append((q,d))
        if len(choices)<2:raise ValueError('insufficient active frames: '+cell['trial_id'])
        picked=[]
        for target in (1.,1.8):
            q,d=min((x for x in choices if x[0]['plan_id'] not in picked),key=lambda x:abs(x[1]-target));picked.append(q['plan_id'])
            prev=None
            if results[q['plan_id']].get('warm_started'):
                valid=[r for i,r in results.items() if i<q['plan_id'] and r.get('solver_accepted') and len(r.get('predicted',[]))==21]
                if valid:prev=valid[-1]
            a,b=run(q,prev,False),run(q,prev,True)
            rows.append(dict(trial_id=cell['trial_id'],plan_id=q['plan_id'],distance_m=d,prior_controls_reconstructed=prev is not None,
                             baseline_ms=1000*a['solve_seconds'],dual_ms=1000*b['solve_seconds'],baseline_objective=a['costs']['total'],
                             dual_objective=b['costs']['total'],homotopy=b['homotopy']))
    assert len(rows)==20
    output={'frame_count':len(rows),'method':'Recorded requests; reconstructed prior controls, but previous slack is unavailable; matching MC seeds. Timings include online budget and may vary.',
            'triggered':sum(x['homotopy']['triggered'] for x in rows),'pre_screen_won':sum(x['homotopy']['pre_screen_won'] for x in rows),
            'secondary_ran':sum(x['homotopy']['secondary_ran'] for x in rows),'secondary_won':sum(x['homotopy']['secondary_won'] for x in rows),
            'mean_objective_delta':float(np.mean([x['dual_objective']-x['baseline_objective'] for x in rows])),
            'mean_added_ms':float(np.mean([x['dual_ms']-x['baseline_ms'] for x in rows])), 'frames':rows}
    (OUT/'stage_a_offline_gate.json').write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')
    print({k:v for k,v in output.items() if k!='frames'})
if __name__=='__main__':main()
