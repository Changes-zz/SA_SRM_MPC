#!/usr/bin/env python3
"""Recreate the crossing investigation without modifying experiments or starting ROS."""
import sys
sys.dont_write_bytecode = True
from pathlib import Path
import json, math, hashlib, os, copy
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
os.chdir(ROOT)
sys.path.insert(0, str(ROOT / 'sa_srm_mpc_ros'))
sys.path.insert(0, str(ROOT))
from benchmarks.risk_measures.posthoc_metrics import read_jsonl
from sa_srm_mpc_ros.worker import _preload_stage4

D88 = ROOT/'results/88_ab1_neighborhood_and_multiseed'
D89 = ROOT/'results/89_risk_measure_comparison'
D90 = ROOT/'results/90_multiseed_and_stress_comparison'
roots = [D88/'mpc_roots/N0_AB1_anchor', D89/'mpc_roots/SA_SRM_MPC', ROOT/'benchmarks/risk_measures/mpc_roots/SA_SRM_MPC']
OUT = ROOT/'paper_results/risk_comparison'

def rows(path):
    data, errors = read_jsonl(path)
    if errors: raise ValueError(f'{path}: {errors}')
    return data

def load(path):
    c = rows(path/'controller.jsonl'); rec = rows(path/'recording.jsonl')
    return dict(path=path, c=c, rec=rec, m=json.loads((path/'posthoc_metrics.json').read_text()), summary=json.loads((path/'summary.json').read_text()),
                req=[x for x in c if x.get('event')=='request'], res={x['plan_id']: x for x in c if x.get('event')=='result'},
                odom=[x for x in rec if x.get('type')=='odom'], truth=[x for x in rec if x.get('type')=='truth' and x.get('id')=='r3_a'])

trials = {}
for group, base, prefix in [('88',D88,'N0_AB1_anchor'),('89/90',D89,'SA_SRM_MPC')]:
    for seed in [1,4401,4402,4403,4404]:
        condition = 'nominal' if seed==1 else 'impaired'
        if group=='88': name=f'{prefix}_crossing_{condition}'+(f'_s{seed}' if seed>=4402 else '')
        else:
            if seed>=4402: base=D90
            name=f'{prefix}_crossing_{condition}'+(f'_{seed}' if seed>=4402 else '')
        trials[group,seed]=load(base/'trials'/name)

def truth_at(d,t):
    tr=sorted(d['truth'],key=lambda x:x['stamp']); ts=np.array([x['stamp'] for x in tr]); pos=np.array([x['position'] for x in tr]);
    lo=max(ts[0],t-.1); hi=min(ts[-1],t+.1)
    vel=np.array([(np.interp(hi,ts,pos[:,j])-np.interp(lo,ts,pos[:,j]))/(hi-lo) for j in range(2)])
    return [float(np.interp(t,ts,pos[:,j])) for j in range(2)]+list(vel)
def yaw_range(d):
    t0=d['m']['first_request_ros']; end=t0+d['m']['arrival_s']; pre=[]
    for x in d['odom']:
        if not t0<=x['stamp']<=end: continue
        if x['position'][1]>1.2: break
        pre.append(math.degrees(math.atan2(math.sin(x['yaw']-math.pi/2),math.cos(x['yaw']-math.pi/2))))
    return max(pre) if pre else None

def active_rtf(d):
    ticks=[x for x in d['c'] if x.get('event')=='watchdog_tick' and x['ros']>=d['m']['first_request_ros']]
    return (ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 else None
def f(x,n=3):
    return '—' if x is None else f'{x:.{n}f}'
def state(x): return ', '.join(f(v,4) for v in x)
def reqres(d,q): return d['res'].get(q['plan_id'],{})
def keyev(d):
    # First observed heading departure of five degrees from north, separately per trial.
    return next(q for q in d['req'] if abs(q['state'][2]-math.pi/2)>=math.radians(5))
def metrics_row(k,d):
    m=d['m']; q=d['req'][0]; first=next((x['ros'] for x in d['req'] if x.get('obstacles')),None)
    return f"| {k[0]} {k[1]} | {f(q['ros'],2)} | {f(m['arrival_s'],2)} | {f(yaw_range(d),1)} | {f(m['min_circle_gap_m'])} | {f(m['min_wall_gap_m'])} | {f(m['low_speed_duration_s'],2)} | {f(m['raw_slsqp_success_fraction'],3)} | {f(m['worker_p95_ms'],1)} | {f(active_rtf(d),3)} | {f(first,2)} |"

def fmt_result(d,q):
    r=reqres(d,q); ob=q.get('obstacles',[]); obs=ob[0] if ob else None
    nearest=min((x for x in d['c'] if x.get('event')=='tick'),key=lambda x:abs(x['ros']-q['ros']))
    return f"{q['plan_id']} | {f(q['ros'],2)} | {state(q['state'])} | {state(truth_at(d,q['ros']))} | {state(obs['mean']) if obs else 'none'} | {f(r.get('omega'),4)} / {f(nearest.get('omega'),4)} | {state([r.get('costs',{}).get(k,float('nan')) for k in ['goal','control','risk','slack']])} | {r.get('status')} / {r.get('solver_success')} / {r.get('fallback_reason','')} | {r.get('warm_started')} | {f(r.get('theta',[[float('nan')]])[0][0] if r.get('theta') and r['theta'][0] else None,4)}"

lines=['# Crossing seeds 4402 and 4403: forensic audit','', 'Generated from the trial files by `python3 benchmarks/risk_measures/forensics_crossing_4402_4403.py`. ROS timestamps are simulation seconds; elapsed times are relative to each trial’s first request. North is yaw π/2. All headings use simulator odometry.','', '## Controller and launch parity','']
for name in ['config.yaml','integration_config.yaml']:
    contents=[(r/name).read_bytes() for r in roots]; parsed=[yaml.safe_load(b) for b in contents]
    lines.append(f"- `{name}`: parsed YAML identical across all three roots: **{all(x==parsed[0] for x in parsed)}**; byte-identical: **{all(x==contents[0] for x in contents)}**. SHA-256 (88, 89, benchmark): {', '.join(hashlib.sha256(x).hexdigest()[:16] for x in contents)}.")
for name in ['environment','integration','mpc','prediction','risk','sa_srm_mpc_gazebo','sa_srm_mpc_ros','settings.py']:
    targets=[str((r/name).resolve()) for r in roots]; lines.append(f"- `{name}`: all symlinks resolve to `{targets[0]}`: **{len(set(targets))==1}**.")
lines+=['','These symlinks establish current filesystem identity, not a historical code snapshot; there is no independent proof of code bytes at execution time.','']
commands={}
for base in [D88,D89,D90]:
    for x in rows(base/'execution.jsonl'):
        if x.get('scenario')=='crossing' and (x.get('variant')=='N0_AB1_anchor' or x.get('method')=='SA_SRM_MPC'):
            commands[(str(base.name),x.get('scan_seed'))]=x['command']
lines+=['Exact recorded crossing launches (the raw argv is preserved here; flag order has no inferred effect):','']
for k,d in trials.items():
    base=d['path'].parents[1].name; cmd=commands.get((base,k[1]))
    lines.append(f"- {k[0]} seed {k[1]}: `{' '.join(cmd) if cmd else 'not found'}`")
lines+=['','Compare paired argv directly above: output and MPC-root paths, port, and flag order may differ; domain, scenario, speed, noise, delay, seed, duration and post-goal settings are visible.','', '## Ten-trial comparison','', 'Crossing yaw is the maximum signed wrapped odometry heading relative to north before the first y > 1.2 m, matching the benchmark publication metric. Active RTF is the watchdog ROS/steady-clock ratio from the first request to the last watchdog tick. Dynamic present is the first request containing at least one obstacle, not proof of correct identity matching.','', '| Experiment seed | First ROS | Arrival s | Crossing yaw ° | Circle gap m | Wall gap m | Low-speed s | Raw success | Worker p95 ms | RTF | Track first ROS |','|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
for k,d in trials.items(): lines.append(metrics_row(k,d))
lines+=['','Initial robot and interpolated obstacle truth at each first request: robot `(x, y, yaw rad, v)`; truth `(x, y, vx, vy)`; velocities are centered 0.2 s position differences (or shorter at recording boundaries), reducing repeated-sample artifacts.','', '| Trial | Robot | Obstacle truth |','|---|---|---|']
for k,d in trials.items(): lines.append(f"| {k[0]} {k[1]} | {state(d['req'][0]['state'])} | {state(truth_at(d,d['req'][0]['ros']))} |")
lines+=['','## Cycle traces and turn onset','','The first literal numerical difference is cycle 1: independent runs have distinct input states, measurements and timings, so exact equality is not expected. The operational turn-onset marker below is the first request with |yaw − north| ≥ 5°, not a claim of a unique causal bifurcation. Results are joined by plan ID; tick omega is the closest tick in ROS time, not necessarily the command produced by that result. Obstacle truth is interpolated at request time; estimate is the first requested dynamic track. Theta is first prediction element; `warm_started` is logged, but preset seed selection and full warm-start buffers are not logged.','']
for seed in [4402,4403]:
    lines += [f'### Seed {seed}','', '| Trial / marker | Plan | Request ROS | Robot x,y,yaw,v | Truth x,y,vx,vy | Estimate x,y,vx,vy | Planned / nearest tick ω | Costs goal,control,risk,slack | Status / success / fallback | Warm | θ first |','|---|---:|---:|---|---|---|---|---|---|---|---:|']
    for g in ['88','89/90']:
        d=trials[g,seed]; q=keyev(d); ix=d['req'].index(q)
        for j in sorted(set([0,max(0,ix-1),ix,min(len(d['req'])-1,ix+1)])):
            z=d['req'][j]; lines.append(f"| {g} {'first' if j==0 else 'onset' if j==ix else 'adjacent'} | {fmt_result(d,z)} |")
    lines += ['', 'First 40 request cycles (logged input and output, paired by cycle index, not synchronized physical time):','','| Cycle | Exp 88 ROS; state x,y,yaw,v; planned ω; status/fallback | Exp 90 ROS; state x,y,yaw,v; planned ω; status/fallback |','|---:|---|---|']
    for i in range(40):
        cells=[]
        for g in ['88','89/90']:
            d=trials[g,seed]; q=d['req'][i]; r=reqres(d,q); cells.append(f"{f(q['ros'],2)}; ({state(q['state'])}); {f(r.get('omega'),4)}; {r.get('status')}/{r.get('fallback_reason','')}")
        lines.append(f'| {i+1} | {cells[0]} | {cells[1]} |')
    for g in ['88','89/90']:
        d=trials[g,seed]; q=keyev(d); t=q['ros']; events=[x for x in d['c'] if (x.get('event') in ['retained_plan_recheck_rejected','solver_failure_stop'] or x.get('event')=='result' and (x.get('fallback_reason') or 'status8_scaled_retry' in x.get('message','') or 'goal_turn_seed' in x.get('message',''))) and abs(x.get('ros',-100)-t)<=1]
        lines.append(f"\n{g} near onset ±1 s: "+('; '.join(f"{x['ros']:.2f} {x['event']} {x.get('fallback_reason','')} {x.get('message','')}" for x in events) or 'none of the specified logged events/fallbacks.') )

lines+=['','## Offline controlled probes','','The worker request is reconstructed from the logged request, using state_stamp, configured sampling seed + plan_id, and logged lidar inputs, including the logged acceleration standard deviation. Peer estimates are retimed by the state-stamp difference to preserve their original age. Each run below clears warm controls/slack, and removes the wall-clock solve deadline to make a repeatable cold-start diagnostic; this is **not** a replay of the hidden warm-start history or the online budget. Thus it cannot establish the exact online counterfactual or prove the cause of the original branch. `sigma` is available from offline predictions; online result records do not contain the full sigma array.','']
engine=_preload_stage4(roots[2])
for seed in [4402,4403]:
    d=trials['89/90',seed]; q=keyev(d); peer=trials['88',seed]; other=min(peer['req'],key=lambda x:abs((x['ros']-peer['req'][0]['ros'])-(q['ros']-d['req'][0]['ros'])))
    base={k:copy.deepcopy(q[k]) for k in ['state','goal','previous','speed_limit','obstacles','static_obstacles']}; base.update(stamp=q['state_stamp'], stamp_basis='lidar_scan', expected_acceleration_std=q['obstacles'][0]['acceleration_std'] if q['obstacles'] else None, seed=int(engine.config['simulation']['sampling_seed'])+q['plan_id'])
    lines += [f'### Seed {seed}, request {q["plan_id"]} at ROS {q["ros"]:.2f} s','', '| Input | Run | ω rad/s | Status | Success | Fallback | Cost total | σ first |','|---|---:|---:|---:|---|---|---:|---:|']
    peer_obstacles=copy.deepcopy(other['obstacles'])
    for ob in peer_obstacles:
        shift=q['state_stamp']-other['state_stamp']
        for key in ['stamp','valid_until','last_observation_stamp']:
            if key in ob: ob[key]+=shift
    for label,req in [('recorded',base),('peer estimate, retimed',dict(base,obstacles=peer_obstacles)),('estimate x + 1 cm',copy.deepcopy(base))]:
        if label=='estimate x + 1 cm' and req['obstacles']: req['obstacles'][0]['mean'][0]+=.01
        for rep in [1,2]:
            engine.solver.seed_solver._last_controls=None; engine.solver.last_slack=None; engine.last_speed_limit=None
            try:
                o=engine.solve(req); s=o['sigma']; sig=s[0][0] if s and s[0] else None
                lines.append(f"| {label} | {rep} | {f(o['controls'][0][1],5)} | {o['status']} | {o['solver_success']} | {o['fallback_reason']} | {f(o['costs']['total'],3)} | {f(sig,5)} |")
            except Exception as e: lines.append(f'| {label} | {rep} | — | — | — | {type(e).__name__}: {e} | — | — |')

lines += ['', 'At the first request, the obstacle is approximately 0.18–0.20 m farther along +x in Exp 90 than in the matched Exp 88 runs; this is also true for seed 4403 despite only a 0.02 s difference in first-request ROS time. At the 5° onset, both Exp 90 requests have positive planned yaw rates and the corresponding Exp 88 requests have negative rates. The probe holds the selected Exp 90 robot state fixed: substituting the retimed reference estimate reverses the cold-start steering sign in both seeds. This establishes sensitivity to those combined estimate differences in the probe, not that any single estimate component or timing shift caused the original closed-loop detour.', '', '## Interpretation and reporting language','','The recorded trajectories show different steering histories for the paired seeds under the same parsed configuration and nominal launch settings. The inputs already differ at the first request; the timed sensor/estimator sequence and any solver warm-start history therefore cannot be held fixed by comparing these runs alone. The logs and cold-start probes do not isolate one change as the root cause of the turn; a stateful replay or controlled rerun would be needed to establish that causal counterfactual.','','Suggested paper wording: “Two impaired crossing trials in the risk-comparison experiment took substantially longer and executed large heading excursions, despite using the same parsed controller configuration as the smooth anchor trials. Their recorded initial times and perception inputs differed; these observations do not isolate a unique cause or demonstrate a controller-code difference.”']
OUT.mkdir(parents=True,exist_ok=True); (OUT/'CROSSING_4402_4403_FORENSICS.md').write_text('\n'.join(lines)+'\n')

fig,ax=plt.subplots(2,2,figsize=(13,9),layout='constrained'); twin=ax[1,1].twinx(); colors={('88',4402):'#0072b2',('89/90',4402):'#d55e00',('88',4403):'#009e73',('89/90',4403):'#cc79a7'}
for k in colors:
 d=trials[k]; col=colors[k]; label=f'Exp {k[0]} · {k[1]}'; t0=d['req'][0]['ros']; end=t0+d['m']['arrival_s']; od=[x for x in d['odom'] if t0<=x['stamp']<=end]; t=np.array([x['stamp']-t0 for x in od]); xy=np.array([x['position'] for x in od]); yaw=np.rad2deg(np.unwrap([x['yaw'] for x in od])-math.pi/2); speed=np.array([np.linalg.norm(x['velocity']) for x in od]); tr=[x for x in d['truth'] if t0<=x['stamp']<=end];
 ax[0,0].plot(xy[:,0],xy[:,1],color=col,label=label); ax[0,0].plot([x['position'][0] for x in tr],[x['position'][1] for x in tr],color=col,ls=':',alpha=.55)
 ax[0,1].plot(t,yaw,color=col,label=label); ax[1,0].plot(t,speed,color=col,label=label)
 ticks=[x for x in d['c'] if x.get('event')=='tick' and t0<=x['ros']<=end]; ax[1,0].plot([x['ros']-t0 for x in ticks],[x['omega'] for x in ticks],color=col,ls='--',alpha=.65)
 qs=d['req']; ts=np.array([q['ros']-t0 for q in qs]); risk=[reqres(d,q).get('costs',{}).get('risk',np.nan) for q in qs]; dist=[np.linalg.norm(np.array(q['obstacles'][0]['mean'][:2])-np.array(q['state'][:2])) if q.get('obstacles') else np.nan for q in qs]; ax[1,1].plot(ts,risk,color=col,label=label); total=[reqres(d,q).get('costs',{}).get('total',np.nan)/1000 for q in qs]; ax[1,1].plot(ts,total,color=col,ls='--',alpha=.7); twin.plot(ts,dist,color=col,ls=':',alpha=.75); sig=[math.sqrt(q['obstacles'][0]['covariance'][0][0]) if q.get('obstacles') else np.nan for q in qs]; twin.plot(ts,sig,color=col,ls='-.',alpha=.6)
ax[0,0].set(title='A · Robot paths and obstacle truth',xlabel='x (m)',ylabel='y (m)'); ax[0,0].axis('equal'); ax[0,0].legend(fontsize=8,loc='best',title='Solid: robot · dotted: obstacle')
ax[0,1].set(title='B · Heading relative to north',xlabel='Elapsed since first request (s)',ylabel='Unwrapped heading (°)'); ax[0,1].axhline(0,color='0.7',lw=.7)
ax[1,0].set(title='C · Speed and executed yaw-rate command',xlabel='Elapsed since first request (s)',ylabel='Speed (m/s), tick ω (rad/s)'); ax[1,0].axhline(0,color='0.7',lw=.7); ax[1,0].text(.02,.97,'Solid: speed  ·  dashed: tick ω',transform=ax[1,0].transAxes,va='top',fontsize=8)
ax[1,1].set(title='D · Cost and tracked obstacle near onset',xlabel='Elapsed since first request (s)',ylabel='Risk; total / 1,000',xlim=(0,6),ylim=(0,15)); twin.set_ylabel('Distance and estimate σx (m)'); ax[1,1].text(.02,.98,'Risk: solid  ·  total / 1000: dashed\nDistance: dotted  ·  estimate σx: dash-dot',transform=ax[1,1].transAxes,va='top',fontsize=8,bbox=dict(facecolor='white',alpha=.8,edgecolor='none'));
for a in ax.flat: a.grid(alpha=.2)
(OUT/'figures').mkdir(exist_ok=True); fig.savefig(OUT/'figures/fig_forensics_crossing_4402_4403.png',dpi=220); plt.close(fig)
print('Wrote report and figure')
