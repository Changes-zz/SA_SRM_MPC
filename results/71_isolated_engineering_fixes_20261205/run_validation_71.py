"""Stage B is locked until every Stage A acceptance criterion has passed."""
from pathlib import Path
import sys,json,argparse,os
P=Path(__file__).resolve().parent

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--resume',action='store_true');args=parser.parse_args()
 gate=P/'gates_passed.json'
 if not gate.exists() or not json.loads(gate.read_text()).get('passed'):
  print('NO-GO: Stage A has not passed all specified gates; no Gazebo launch.');return 2
 import runtime_67 as r
 from view_session import allocate
 r.verify();entries=json.loads((P/'validation_manifest.json').read_text())['entries'];assert len(entries)==18
 receipt=P/'trial_execution.jsonl';completed=[json.loads(x) for x in receipt.read_text().splitlines()] if receipt.exists() and args.resume else []
 if receipt.exists() and not args.resume:raise FileExistsError('Use --resume; completed trials are immutable')
 keys=[x['trial_id'] for x in completed];assert len(keys)==len(set(keys));domain,port,locks=allocate(P/'session_locks')
 try:
  for cell in entries:
   if cell['trial_id'] in keys:
    d=P/'trials'/cell['trial_id'];assert json.loads((d/'trial_spec.json').read_text())==cell;assert (d/'outcome.json').exists();continue
   out=r.run(cell,domain,port,P)
   with receipt.open('a') as f:f.write(json.dumps(out)+'\n');f.flush();os.fsync(f.fileno())
 finally:
  for lock in locks:lock.close()
 return 0
if __name__=='__main__':raise SystemExit(main())
