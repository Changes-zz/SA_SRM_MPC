"""Audit the actual process/trace evidence against all forty frozen cells."""
from pathlib import Path
import json,hashlib,math,sys
import numpy as np
from prepare import OUT,ROOT,SRC,sha,save,protected,source_hashes

def main():
 cells=[c for c in json.loads((OUT/'trials_manifest.json').read_text())['entries'] if c['group']=='nominal'];audit=[]
 receipts=[json.loads(s) for s in (OUT/'trial_execution.jsonl').read_text().splitlines()];assert len(receipts)==40
 assert {r['trial_id'] for r in receipts}=={c['trial_id'] for c in cells}
 for c in cells:
  d=OUT/'trials'/c['trial_id'];log=(d/'simulation.log').read_text();commands=json.loads((d/'commands.json').read_text())
  assert 'Frozen scene spec SHA256: '+sha(d/'trial_spec.json') in log
  assert 'Experiment controller source: '+str(SRC/'sa_srm_mpc_ros/node.py') in log
  sim=commands['commands'][1][1]
  assert f'gazebo_seed:={c["gazebo_seed"]}' in sim and f'trial_spec:={d/"trial_spec.json"}' in sim
  assert f'spawn_x:={c["spawn"][0]}' in sim and f'spawn_y:={c["spawn"][1]}' in sim and f'spawn_yaw:={c["yaw"]}' in sim
  assert commands['manifest_sha256']==sha(OUT/'trials_manifest.json')
  first=None;count=0;trace_end=None;observed_q=set();request_count=0
  for line in (d/'recording.jsonl').read_text().splitlines():
   r=json.loads(line)
   if r.get('type')=='odom':first=r;break
  assert first is not None
  spawn_error=float(np.linalg.norm(np.subtract(first['position'][:2],c['spawn'])));yaw_error=float(abs(math.atan2(math.sin(first['yaw']-c['yaw']),math.cos(first['yaw']-c['yaw']))))
  assert spawn_error<.02 and yaw_error<.02,(c['trial_id'],spawn_error,yaw_error)
  for line in (d/'controller.jsonl').read_text().splitlines():
   r=json.loads(line)
   if r.get('event')=='request':
    request_count+=1;assert r.get('perception_mode')=='lidar_scene'
    assert r.get('solve_budget',0)<=.085+1e-9
    for obstacle in r.get('obstacles',[]):
     if 'acceleration_std' in obstacle:observed_q.add(obstacle['acceleration_std'])
   if r.get('event')=='result':
    count+=1;assert r.get('decision_variables')==40
   if r.get('event')=='trace_end':trace_end=r
  assert count>0 and request_count>0 and trace_end and trace_end.get('dropped')==0
  assert observed_q=={.4},(c['trial_id'],observed_q)
  metrics=json.loads((d/'posthoc_metrics.json').read_text());assert not metrics['validity']['errors']
  audit.append(dict(trial_id=c['trial_id'],manifest_driver_hash_verified=True,isolated_controller_verified=True,gazebo_seed_command_verified=True,first_odom_spawn_error_m=spawn_error,first_odom_yaw_error_rad=yaw_error,result_frames=count,request_count=request_count,observed_cv_acceleration_std=list(observed_q),all_decision_variables=40,trace_dropped=trace_end['dropped'],safe_arrival=metrics['safe_arrival']))
 assert protected()==json.loads((OUT/'protected_sha256.json').read_text())
 assert source_hashes()==json.loads((OUT/'frozen_source_sha256.json').read_text())
 save(OUT/'execution_integrity.json',dict(status='passed',trials=40,result_frames=sum(a['result_frames'] for a in audit),mainline_unchanged=True,runtime_unchanged=True,audit=audit));print('Forty actual trial executions verified')
if __name__=='__main__':main()
