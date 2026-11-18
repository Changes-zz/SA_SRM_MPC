"""Summarize only trials actually recorded, retaining execution evidence."""
import collections
import csv
import json
import math
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parent
scenarios={'turn90':(.5,0.),'turn180':(.5,0.),'straight02':(.2,0.),'straight1m':(1.,0.)}

def run(name,goal):
    p=ROOT/name
    trace=[json.loads(s) for s in (p/'controller.jsonl').open()]
    events=[json.loads(s) for s in (p/'boundary.jsonl').open()]
    odom=list(csv.DictReader((p/'odom.csv').open()))
    health=json.load((p/'observer_health.json').open())
    data=json.load((p/'analysis.json').open())
    goal_record=next((r for r in trace if r['event']=='goal_reached'),None)
    transitions=[r for r in events if r['event']=='boundary_transition']
    active=total=0.
    if transitions:
        end=min(goal_record['ros'] if goal_record else events[-1]['sim'],events[-1]['sim'])
        for i,t in enumerate(transitions):
            stop=min(end, transitions[i+1]['sim'] if i+1<len(transitions) else end)
            delta=max(0.,stop-t['sim'])
            total+=delta
            if t['gate_active']:active+=delta
    counts=collections.Counter()
    for a,b in zip(odom,odom[1:]):
        dt=float(b['stamp'])-float(a['stamp'])
        if not 0<dt<=.2: continue
        yaw=float(b['yaw']);c,s=math.cos(yaw),math.sin(yaw)
        vdiff=(c*(float(b['x'])-float(a['x']))+s*(float(b['y'])-float(a['y'])))/dt
        direct=c*float(b['vx'])+s*float(b['vy'])
        avg=c*(float(a['vx'])+float(b['vx']))/2+s*(float(a['vy'])+float(b['vy']))/2
        counts['samples']+=1
        counts['diff_reverse']+=vdiff<-.0005
        counts['direct_reverse']+=direct<-.0005
        counts['diff_and_avg_reverse']+=vdiff<-.0005 and avg<-.0005
        counts['near_zero_diff']+=-.0005<=vdiff<0
    states_by_stamp={r['stamp']:r for r in trace if r['event']=='state'}
    plans=[r for r in trace if r['event']=='result' and r.get('accepted')]
    negative_plans=[r for r in plans if r['state_stamp'] in states_by_stamp and states_by_stamp[r['state_stamp']]['v']<0]
    future=[row[3] for r in plans for row in r.get('predicted',[])[1:]]
    measured=[r['v'] for r in trace if r['event']=='state']
    result={'success':data['success'],'issues':data['issues'],'last_distance':data['last_distance'],
            'last_speed':data['last_speed'],'goal_latched':data['goal_latched'],
            'duration_to_goal_sim':goal_record['ros']-float(odom[0]['stamp']) if goal_record else None,
            'boundary_active_fraction':active/total if total else None,'boundary_window_s':total,
            'boundary_expiry':sum(e['event']=='boundary_transition' and e['reason']=='expired' for e in events),
            'expired_nonzero_wheel':sum(e['wheel_enabled'] and e['sim']>=e['expires'] for e in events),
            'event_gaps':sum(b['event_seq']!=a['event_seq']+1 for a,b in zip(events,events[1:])),
            'plans':data['plans'],'state_invalid':data['state_and_zero_commands']['state_invalid_reasons'],
            'measured_signed_state':{'count':len(measured),'negative':sum(v<0 for v in measured),
                                     'min':min(measured) if measured else None},
            'accepted_negative_initial_plans':len(negative_plans),
            'future_speed_min':min(future) if future else None,
            'future_speed_below_minus_1e_6':sum(v< -1e-6 for v in future),
            'accepted_accel_outside_bounds':sum(not -1.-1e-9<=r['a']<=1.+1e-9 for r in plans),
            'reverse':dict(counts), 'health_last':health[-1] if health else None,
            'loop_wall_max':max((x['loop_max_s'] for x in health),default=None),
            'reader_wall_max':max((x.get('reader_wall_max_s',0) for x in health),default=None),
            'remaining':data['remaining']}
    return result

if __name__=='__main__':
    all_results={k:run(k,v) for k,v in scenarios.items() if (ROOT/k/'analysis.json').exists()}
    (ROOT/'trial_summary.json').write_text(json.dumps(all_results,indent=2)+'\n')
    for name,r in all_results.items():
        print(name,{k:r[k] for k in ('success','issues','last_distance','last_speed','boundary_active_fraction',
                                    'boundary_expiry','expired_nonzero_wheel','event_gaps','reverse')})
