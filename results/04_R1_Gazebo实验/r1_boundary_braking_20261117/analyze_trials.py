"""Analyze saved execution and stopping evidence without changing artifacts."""
import bisect
from collections import Counter
import csv
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE=Path(__file__).resolve().parent
scenarios={'straight_02_samecap':(.2,0.),'straight_1m':(1.,0.),'turn90':(.5,0.)}

def run(name,goal):
    p=HERE/name
    trace=[json.loads(s) for s in (p/'controller.jsonl').open()]
    odom=list(csv.DictReader((p/'odom.csv').open()))
    cmds=list(csv.DictReader((p/'commands.csv').open()))
    events=[json.loads(s) for s in (p/'boundary.jsonl').open()]
    analysis=json.load((p/'analysis.json').open())
    health=json.load((p/'observer_health.json').open())
    states=[r for r in trace if r['event']=='state']
    state_times=[r['ros'] for r in states]
    ticks=[r for r in trace if r['event']=='tick']
    goal_event=next((r for r in trace if r['event']=='goal_reached'),None)
    transitions=[r for r in events if r['event']=='boundary_transition']
    if transitions:
        window_start=transitions[0]['sim']
        window_end=goal_event['ros'] if goal_event else events[-1]['sim']
        window_end=max(window_start,min(window_end,events[-1]['sim']))
        active=duration=0.
        for i,r in enumerate(transitions):
            start=max(window_start,r['sim'])
            end=min(window_end,transitions[i+1]['sim'] if i+1<len(transitions) else window_end)
            if end>start:
                duration+=end-start
                if r['gate_active']: active+=end-start
        fraction=active/duration if duration else None
    else:
        fraction=duration=None
    request_times=[r['state_stamp'] for r in trace if r['event']=='request']
    boundary=Counter((r['event'],r['reason']) for r in events)
    expiry=sum(e['wheel_enabled'] and e['sim']>=e['expires'] for e in events)
    gaps=sum(b['event_seq']!=a['event_seq']+1 for a,b in zip(events,events[1:]))
    last=odom[-1]
    goal_obs=None
    stop_obs=None
    if goal_event:
        k=min(range(len(odom)),key=lambda i:abs(float(odom[i]['stamp'])-goal_event['ros']))
        goal_obs=odom[k]
        stop_obs=next((r for r in odom[k+1:] if float(r['speed'])<.005),None)
    data={'success':analysis['success'],'issues':analysis['issues'],'plans':analysis['plans'],
          'duration_to_goal_sim_s': goal_event['ros']-float(odom[0]['stamp']) if goal_event else None,
          'boundary_active_fraction_before_goal':fraction,'boundary_window_s':duration,
          'boundary_expiry_count':boundary[('boundary_transition','expired')],
          'expired_wheel_events':expiry,'event_sequence_gaps':gaps,
          'watchdog_stop_reasons':analysis['state_and_zero_commands']['watchdog_stop_reasons'],
          'state_invalid_reasons':analysis['state_and_zero_commands']['state_invalid_reasons'],
          'position_error_m':analysis['last_distance'],'residual_speed_mps':analysis['last_speed'],
          'goal_sample':goal_obs,'stop_sample':stop_obs,
          'request_state_interval_median_s':float(np.median(np.diff(request_times))) if len(request_times)>1 else None,
          'observer_health_last':health[-1] if health else None,
          'observer_trace_max_s':max((r['trace_max_s'] for r in health),default=None),
          'observer_loop_max_s':max((r['loop_max_s'] for r in health),default=None),
          'last_boundary_event':events[-1]}
    origin=float(odom[0]['stamp'])
    ot=np.array([float(r['stamp'])-origin for r in odom])
    error=np.array([math.hypot(float(r['x'])-goal[0],float(r['y'])-goal[1]) for r in odom])
    forward=[math.cos(float(r['yaw']))*float(r['vx'])+math.sin(float(r['yaw']))*float(r['vy']) for r in odom]
    fig,ax=plt.subplots(3,1,figsize=(10,8),sharex=True)
    ax[0].plot(ot,error,label='position error');ax[0].set_ylabel('error (m)')
    ax[1].plot(ot,forward,label='actual forward v',alpha=.8)
    ax[1].step([float(r['emitted_ros'])-origin for r in cmds],[float(r['v']) for r in cmds],where='post',alpha=.7,label='command v')
    ax[1].set_ylabel('speed (m/s)');ax[1].legend()
    ax[2].plot([r['ros']-origin for r in ticks if r.get('a') is not None],
               [r['a'] for r in ticks if r.get('a') is not None],label='MPC first acceleration')
    ax[2].set(xlabel='simulation time (s)',ylabel='acceleration (m/s²)')
    for a in ax: a.grid();a.legend()
    fig.tight_layout();fig.savefig(p/'control_diagnostics.png',dpi=140);plt.close(fig)
    return data

if __name__=='__main__':
    result={name:run(name,goal) for name,goal in scenarios.items()}
    (HERE/'trials_summary.json').write_text(json.dumps(result,indent=2)+'\n')
    for name,d in result.items():
        print(name,{k:d[k] for k in ('success','issues','duration_to_goal_sim_s','boundary_active_fraction_before_goal',
              'boundary_expiry_count','expired_wheel_events','event_sequence_gaps','position_error_m','residual_speed_mps')})
