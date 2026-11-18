"""Correlate negative interval velocities with measured yaw rate and commands."""
import bisect
import csv
import json
import math
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parent
results={}
for name in ('turn90','turn180'):
    folder=ROOT/name
    rows=list(csv.DictReader((folder/'odom.csv').open()))
    cmds=list(csv.DictReader((folder/'commands.csv').open()))
    times=[float(r['emitted_ros']) for r in cmds]
    reverse=[]
    for a,b in zip(rows,rows[1:]):
        dt=float(b['stamp'])-float(a['stamp'])
        if not 0<dt<=.2:continue
        y=float(b['yaw']);c,s=math.cos(y),math.sin(y)
        diff=(c*(float(b['x'])-float(a['x']))+s*(float(b['y'])-float(a['y'])))/dt
        current=c*float(b['vx'])+s*float(b['vy'])
        avg=c*(float(a['vx'])+float(b['vx']))/2+s*(float(a['vy'])+float(b['vy']))/2
        if diff>=-.0005:continue
        idx=bisect.bisect_right(times,float(b['stamp']))-1
        cmd=cmds[idx] if idx>=0 else None
        reverse.append({'stamp':float(b['stamp']),'diff':diff,'direct':current,'avg_direct':avg,
                        'actual_omega':float(b['omega']),
                        'cmd_v':float(cmd['v']) if cmd else None,
                        'cmd_omega':float(cmd['omega']) if cmd else None})
    results[name]={'count':len(reverse),
                   'also_avg_reverse':sum(x['avg_direct']<-.0005 for x in reverse),
                   'actual_turning_over_0_1':sum(abs(x['actual_omega'])>.1 for x in reverse),
                   'cmd_v_zero':sum(x['cmd_v']==0 for x in reverse),
                   'direct_min':min(x['direct'] for x in reverse),
                   'diff_min':min(x['diff'] for x in reverse),
                   'reverse_samples':reverse,
                   'note':'Commands chosen by timestamp are diagnostic, not proof of wheel execution.'}
(ROOT/'turn_reverse_context.json').write_text(json.dumps(results,indent=2)+'\n')
for n,r in results.items():print(n,{k:v for k,v in r.items() if k!='reverse_samples'})
