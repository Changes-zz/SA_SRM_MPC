#!/usr/bin/env python3
"""Counterfactual margin evaluation of already-extracted circles."""
import argparse,json
from pathlib import Path
from collections import defaultdict
import numpy as np
from lidar_evaluate import truth_at,matches


def evaluate(rows):
    alltruth=defaultdict(list)
    for r in rows:
        if r['type']=='truth':alltruth[r['id']].append((r['stamp'],r['position']))
    truth={}
    for ident,v in alltruth.items():
        v.sort(key=lambda x:x[0]); t=np.asarray([x[0] for x in v]); keep=np.r_[True,np.diff(t)>0]
        truth[ident]=(t[keep],np.asarray([x[1] for x in v])[keep])
    samples=[]
    for r in rows:
        if r['type']!='raw':continue
        states=[]
        for t in truth.values():
            state=truth_at(t,r['stamp'])
            if state is not None: states.append(state)
        for i,j in matches(states,r['circles'],.6):
            circle=r['circles'][j]; error=float(np.linalg.norm(np.asarray(circle[:2])-states[i][:2])); samples.append((error,circle[3]))
    results={}
    for margin in (.03,.05):
        gap=np.asarray([max(.2,raw+margin)-(.2+err) for err,raw in samples])
        excess=np.asarray([max(.2,raw+margin)-.2 for err,raw in samples])
        results[str(margin)]={'samples':len(gap),'full_true_disk_covered_fraction':float(np.mean(gap>=0)) if len(gap) else None,
                              'minimum_coverage_margin_m':float(np.min(gap)) if len(gap) else None,
                              'mean_effective_radius_excess_m':float(np.mean(excess)) if len(excess) else None}
    return {'by_enlargement_m':results,'limitation':'Counterfactual applies to recorded fitted radii only; rerunning extractor may alter merging, circle fits and detections. Not a safety guarantee.'}


def main():
    p=argparse.ArgumentParser();p.add_argument('input');p.add_argument('--output',required=True);a=p.parse_args()
    result=evaluate([json.loads(x) for x in Path(a.input).read_text().splitlines()]);Path(a.output).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
