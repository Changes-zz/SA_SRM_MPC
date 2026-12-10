"""Final receipts: all 12 runs present, source paths/configs/gates independently checked."""
import hashlib,json,re
from pathlib import Path
import yaml
from prepare import OUT,ROOT,save
rows=json.loads((OUT/'summary.json').read_text())
assert len(rows)==12
assert {(r['dt_s'],r['scene']) for r in rows}=={(dt,s) for dt in (.1,.15,.2) for s in ('crossing','dual','mixed','occlusion')}
receipts=[]
for d in sorted((OUT/'nominal').glob('*/*_01')):
 tr=json.loads((d/'trial.json').read_text());summary=json.loads((d/'summary.json').read_text())
 cfg=OUT/'configs'/f'dt{tr["dt"]:.2f}'
 log=(d/'simulation.log').read_text()
 for module in ('node.py','lidar_obstacle_bridge.py'):
  assert str(OUT/'experiment_src/sa_srm_mpc_ros'/module) in log,(d,module)
 config_hash=hashlib.sha256((cfg/'config.yaml').read_bytes()).hexdigest();assert config_hash in log,d
 for name in ('config.yaml','integration_config.yaml','prediction_config.yaml'):
  assert (d/('mpc_'+name)).read_bytes()==(cfg/name).read_bytes()
  m=yaml.safe_load((cfg/name).read_text())['model'];assert m['horizon']==20 and m['dt']==tr['dt']
 bridge=yaml.safe_load((d/'lidar_config.yaml').read_text())['bridge'];assert bridge['sample_period']==tr['dt'] and bridge['horizon']==20 and bridge['max_observation_age']==.3
 assert tr['solve_budget_s']==.15 and tr['rtf']==1 and tr['plan_steps']==3
 ev=[json.loads(s) for s in (d/'controller.jsonl').read_text().splitlines()]
 ends=[e for e in ev if e['event']=='trace_end'];assert ends and ends[-1]['dropped']==0,d
 results=[e for e in ev if e['event']=='result'];assert results
 assert all(not e.get('homotopy') for e in results)
 identity=all(abs(e['costs']['total']-sum(e['costs'][k] for k in ('goal','control','risk','slack')))<=1e-8*max(1,e['costs']['total']) for e in results)
 assert identity,d
 receipts.append(dict(trial=str(d.relative_to(OUT)),config_sha256=config_hash,results=len(results),cost_identity_passed=identity,
   verified_controller_source=True,verified_lidar_source=True,trace_dropped=ends[-1]['dropped'],
   controller_trace_sha256=hashlib.sha256((d/'controller.jsonl').read_bytes()).hexdigest(),
   recording_sha256=hashlib.sha256((d/'recording.jsonl').read_bytes()).hexdigest()))
protected=json.loads((OUT/'protected_sha256.json').read_text());assert all(hashlib.sha256((ROOT/p).read_bytes()).hexdigest()==h for p,h in protected.items())
origin=json.loads((OUT/'experiment_origin_audit.json').read_text());assert all(hashlib.sha256((OUT/'experiment_src'/p).read_bytes()).hexdigest()==r['sha256'] for p,r in origin.items())
save(OUT/'verification.json',dict(completed_trials=12,normal_trials_only=True,protected_files_verified=len(protected),experiment_python_files_verified=len(origin),receipts=receipts))
print('Verified all 12 trials, exact runtime configuration/source paths, cost identities, zero trace drops, and protected sources')
