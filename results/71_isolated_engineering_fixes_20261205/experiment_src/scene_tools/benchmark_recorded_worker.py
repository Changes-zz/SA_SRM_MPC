#!/usr/bin/env python3
"""Replay recorded lidar requests under optional taskset, without ROS or drive."""
import argparse
import json
from pathlib import Path
import sys
import time
import numpy as np


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('trial',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--limit',type=int,default=80)
    args=p.parse_args();root=Path(__file__).resolve().parents[2]
    sys.path[:0]=[str(root),str(root/'sa_srm_mpc_ros')]
    from sa_srm_mpc_ros.srm_shadow import ShadowEngine
    trace=[json.loads(x) for x in (args.trial/'controller.jsonl').read_text().splitlines()]
    scenes=[r for r in (json.loads(x) for x in (args.trial/'recording.jsonl').read_text().splitlines())
            if r['type']=='scene' and r.get('valid')]
    requests=[r for r in trace if r['event']=='request']
    selected=np.unique(np.linspace(0,len(requests)-1,min(args.limit,len(requests)),dtype=int))
    engine=ShadowEngine(root/'integration_config.yaml');results=[]
    for index in selected:
        r=requests[index]
        candidates=[s for s in scenes if s['stamp']<=r['state_stamp']<s['valid_until']]
        if not candidates:continue
        scene=max(candidates,key=lambda s:s['stamp'])
        data={'state':r['state'],'stamp':r['state_stamp'],'goal':r['goal'],'previous':r['previous'],
            'obstacles':r['obstacles'],'static_obstacles':scene['static_obstacles'],
            'speed_limit':r['speed_limit'],'solve_budget':.15,'stamp_basis':'lidar_scan',
            'expected_acceleration_std':.4,'fixed_frame':scene['frame'],
            'seed':int(engine.config['simulation']['sampling_seed'])+r['plan_id']}
        started=time.monotonic();out=engine.solve(data);elapsed=time.monotonic()-started
        results.append({'plan_id':r['plan_id'],'seconds':elapsed,'accepted':out['accepted'],
                        'fallback':out['fallback_reason'],'static_count':len(scene['static_obstacles'])})
    times=[r['seconds'] for r in results]
    import os
    summary={'cpu_affinity':sorted(os.sched_getaffinity(0)),'requests':len(results),
        'sample_count':engine.config['model']['sample_count'],'horizon':engine.config['model']['horizon'],
        'solve_p50_s':float(np.percentile(times,50)),'solve_p95_s':float(np.percentile(times,95)),
        'solve_max_s':max(times),'p95_under_150ms':bool(np.percentile(times,95)<.15),
        'results':results,'limitations':['CPU affinity limits available cores; it does not emulate Jetson clock speed, architecture, memory or thermal throttling.',
          'Offline recorded-input replay excludes ROS transport, closed-loop timing, and physical vehicle execution.']}
    args.output.write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if k!='results'},indent=2))


if __name__=='__main__':main()
