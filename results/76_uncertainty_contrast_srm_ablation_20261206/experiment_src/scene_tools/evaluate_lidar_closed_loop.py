#!/usr/bin/env python3
"""Summarize simulated truth and control traces; linear segment clearance."""
import argparse,json,math
from collections import defaultdict,Counter
from pathlib import Path
import numpy as np
from moving_lidar_evaluate import evaluate as evaluate_perception


def minimum_linear_gap(odom, truth, radius):
    if len(odom)<2 or len(truth)<2:return None
    odom=sorted(odom,key=lambda x:x[0]); truth=sorted(truth,key=lambda x:x[0]);
    ot=np.array([v[0] for v in odom]); tt=np.array([v[0] for v in truth]); op=np.array([v[1] for v in odom]); tp=np.array([v[1] for v in truth])
    # Collapse repeated timestamps before interpolation.
    ou=np.r_[True,np.diff(ot)>1e-9]; tu=np.r_[True,np.diff(tt)>1e-9]; ot,op,tt,tp=ot[ou],op[ou],tt[tu],tp[tu]
    if len(ot)<2 or len(tt)<2:return None
    lo=max(ot[0],tt[0]);hi=min(ot[-1],tt[-1]);grid=np.unique(np.r_[ot[(ot>=lo)&(ot<=hi)],tt[(tt>=lo)&(tt<=hi)]])
    if len(grid)<2:return None
    interpolate=lambda t,p:np.column_stack([np.interp(grid,t,p[:,i]) for i in range(2)])
    rel=interpolate(ot,op)-interpolate(tt,tp); delta=rel[1:]-rel[:-1]; den=np.sum(delta*delta,axis=1)
    alpha=np.clip(np.divide(-np.sum(rel[:-1]*delta,axis=1),den,out=np.zeros_like(den),where=den>0),0,1)
    return float(np.min(np.linalg.norm(rel[:-1]+alpha[:,None]*delta,axis=1))-radius)


def main():
    p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--output',required=True);a=p.parse_args();root=Path(a.directory)
    rows=[json.loads(x) for x in (root/'recording.jsonl').read_text().splitlines()]
    trace=[json.loads(x) for x in (root/'controller.jsonl').read_text().splitlines()]
    truth=defaultdict(list);odom=[]
    for r in rows:
        if r['type']=='truth':truth[r['id']].append((r['stamp'],r['position']))
        elif r['type']=='odom':odom.append((r['stamp'],r['position']))
    results=[r for r in trace if r.get('event')=='result'];times=[r['elapsed'] for r in results if isinstance(r.get('elapsed'),(int,float)) and math.isfinite(r['elapsed'])]
    accepted=sum(r.get('accepted') is True for r in results);goals=[r['ros'] for r in trace if r.get('event')=='goal_reached']
    out={'goal_reached':bool(goals),'goal_stamp':goals[0] if goals else None,'results':len(results),
         'accepted':accepted,'acceptance_fraction':accepted/len(results) if results else None,
         'solve_elapsed_p95_s':float(np.percentile(times,95)) if times else None,
         'min_surface_gap_m':{k:minimum_linear_gap(odom,v,.5) for k,v in truth.items()},
         'trace_events':dict(Counter(r.get('event') for r in trace)),
         'limitations':['piecewise-linear interpolation is an approximation and assumes obstacle radius .2 m and robot radius .3 m',
                        'unobserved periods, missed ground truth samples and intersample acceleration are not bounded',
                        'scene visibility incomplete is not treated as collision-free']}
    try:
        out['perception'] = evaluate_perception(root/'recording.jsonl')
    except (ValueError, KeyError, TypeError, IndexError) as exc:
        out['perception'] = {'error': str(exc)}
    Path(a.output).write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out,indent=2))

if __name__=='__main__':main()
