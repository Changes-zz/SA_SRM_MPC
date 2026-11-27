"""Restore only this round's failed solver/scheduling tuning, preserving other work."""
from pathlib import Path
import hashlib
import json

root=Path(__file__).resolve().parents[3]
data=root/'results/44_wall_dynamic_completion_20261126'
previous=root/'results/43_wall_dynamic_fix_20261126/snapshots/final_control'
restored={}
for name in ('integration/solver.py','integration_config.yaml','sa_srm_mpc_ros/sa_srm_mpc_ros/node.py'):
    contents=(previous/name).read_bytes()
    (root/name).write_bytes(contents)
    restored[name]=hashlib.sha256(contents).hexdigest()
# Candidate-only tests remain frozen with the implementation in snapshots.
p=root/'tests/test_budget_candidate.py';s=p.read_text();marker='\n\ndef test_infeasible_seed_does_not_block_more_expensive_feasible_timeout_candidate'
if marker in s:s=s[:s.index(marker)].rstrip()+'\n';p.write_text(s)
p=root/'tests/test_integration_solver.py';s=p.read_text().replace("assert 1e-4 <= options[0]['ftol'] <= 3e-4", "assert options[0]['ftol']<=1e-5");p.write_text(s)
p=root/'sa_srm_mpc_ros/test/test_ros_watchdog.py';s=p.read_text();marker='\n\ndef test_submit_reserves_observed_solve_time_above_fifty_ms'
if marker in s:s=s[:s.index(marker)].rstrip()+'\n';p.write_text(s)
(data/'rollback.json').write_text(json.dumps({'solver_candidate_enabled':False,'restored_from':str(previous),
    'sha256':restored,'retained':['lidar lost reconciliation/lifetime','normal L-wall path','scan impairment validation tools']},indent=2)+'\n')
print('Restored prior solver, integration config and submission scheduling; tracking and L-wall changes retained',flush=True)
