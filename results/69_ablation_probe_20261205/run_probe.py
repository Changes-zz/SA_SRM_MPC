#!/usr/bin/env python3
"""Serial, immutable-input 67 runner for 69; every attempt retained."""
from pathlib import Path
import argparse, json, sys, os, hashlib
P=Path(__file__).resolve().parent; B=P.parent/'67_statistical_eval_framework_20261204'
sys.path.insert(0,str(B));import run_suite as r
from view_session import allocate
parser=argparse.ArgumentParser();parser.add_argument('--limit',type=int,default=0);args=parser.parse_args()
manifest=json.loads((P/'probe_manifest.json').read_text())['entries']; receipt=P/'trial_execution.jsonl'
completed=[json.loads(x)['trial_id'] for x in receipt.read_text().splitlines()] if receipt.exists() else []
assert len(completed)==len(set(completed))
r.verify()
frozen=json.loads((P/'frozen_inputs_sha256.json').read_text())
for name,expected in frozen.items():
 assert hashlib.sha256((P/name).read_bytes()).hexdigest()==expected, name
domain,port,locks=allocate(P/'session_locks'); real_save=r.save
try:
 n=0
 for cell in manifest:
  if cell['trial_id'] in completed:continue
  if args.limit and n>=args.limit:break
  r.CONFIG=P/'configs'/cell['variant']; original=dict(cell)
  def save(path,obj):
   if Path(path).name=='trial.json':obj=dict(obj,config_name=original['variant'],control_scheduler='67 frozen source, isolated variant config; see trial_spec.json')
   return real_save(path,obj)
  r.save=save
  result=r.run(cell,domain,port,P);result['variant']=cell['variant']
  with receipt.open('a') as f:f.write(json.dumps(result)+'\n');f.flush();os.fsync(f.fileno())
  n+=1
finally:
 for lock in locks:lock.close()
