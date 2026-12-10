#!/usr/bin/env python3
"""Join slow solver results to the corresponding request."""
import argparse,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('trace');p.add_argument('--output',required=True);p.add_argument('--threshold',type=float,default=.08);a=p.parse_args()
rows=[json.loads(line) for line in Path(a.trace).read_text().splitlines()]
requests={};changes={};previous=None
for row in rows:
    if row.get('event')=='request':
        requests[row['plan_id']]=row
        changes[row['plan_id']]=previous is not None and previous!=row.get('speed_limit')
        previous=row.get('speed_limit')
with open(a.output,'w') as out:
    for r in rows:
        if r.get('event')!='result' or not ((r.get('elapsed') or 0)>a.threshold or r.get('fallback_reason') in ('dynamic_solve_budget','static_solve_budget','budget_candidate')): continue
        q=requests.get(r.get('plan_id'),{});reason=r.get('fallback_reason');iterations=r.get('iterations')
        if reason in ('dynamic_solve_budget','static_solve_budget','budget_candidate') and iterations==0: iterations=None
        item=dict(plan_id=r.get('plan_id'),stamp=r.get('ros'),elapsed=r.get('elapsed'),status=r.get('status'),reason=reason,iterations=iterations,warm_started=r.get('warm_started'),state=q.get('state'),dynamic_count=q.get('dynamic_count'),static_count=q.get('static_count'),speed_limit=q.get('speed_limit'),speed_changed=changes.get(r.get('plan_id')))
        out.write(json.dumps(item,allow_nan=False)+'\n')
