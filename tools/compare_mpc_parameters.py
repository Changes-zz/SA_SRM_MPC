#!/usr/bin/env python3
"""Compare independent parameter profiles with unchanged MPC and lidar code."""
import argparse
from collections import Counter
from copy import deepcopy
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'tools/scene_video'))
sys.path.insert(0, str(ROOT / 'sa_srm_mpc_ros/tools'))
import numpy as np
import yaml

PROFILES = {
    'baseline': (0.001, 0.002, 1.0, 0.4),
    'turn_a': (0.5, 0.5, 1.0, 0.4),
    'turn_b': (1.0, 1.0, 1.0, 0.4),
    'turn_mid': (0.05, 0.05, 1.0, 0.4),
    'turn_a_goal06': (0.5, 0.5, 0.6, 0.4),
    'speed025': (0.001, 0.002, 1.0, 0.25),
    'speed060': (0.001, 0.002, 1.0, 0.6),
}


def dump(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def source_hashes():
    files = [ROOT/'config.yaml', ROOT/'integration_config.yaml', ROOT/'settings.py',
             ROOT/'docs/01_任务书与总体设计/SA_SRM_MPC_算法实现任务书.md']
    for name in ('mpc', 'environment', 'prediction', 'risk', 'integration',
                 'sa_srm_mpc_ros/sa_srm_mpc_ros'):
        files.extend((ROOT/name).glob('*.py'))
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}


def prepare_profiles(output, names):
    cfg = yaml.safe_load((ROOT/'config.yaml').read_text())
    for name in names:
        rw,dw,qg,speed=PROFILES[name]
        folder = output/'profiles'/name
        folder.mkdir(parents=True)
        for entry in ('mpc', 'environment', 'prediction', 'risk', 'integration',
                      'sa_srm_mpc_ros', 'sa_srm_mpc_gazebo', 'settings.py'):
            (folder/entry).symlink_to(ROOT/entry, target_is_directory=(ROOT/entry).is_dir())
        changed = deepcopy(cfg)
        changed['cost']['control_diagonal'][1] = rw
        changed['cost']['change_diagonal'][1] = dw
        changed['cost']['goal_weight'] = qg
        if name == 'baseline':
            (folder/'config.yaml').write_bytes((ROOT/'config.yaml').read_bytes())
        else:
            (folder/'config.yaml').write_text(yaml.safe_dump(changed, sort_keys=False))
        (folder/'integration_config.yaml').write_bytes((ROOT/'integration_config.yaml').read_bytes())
        dump(folder/'profile.json', dict(name=name, R_omega=rw, D_omega=dw,
                                        goal_weight=qg, speed_limit=speed))
    dump(output/'profiles.json', {name: dict(R_omega=r, D_omega=d, goal_weight=q,
                                           speed_limit=v) for name,(r,d,q,v) in PROFILES.items()})


def prepare(output):
    output.mkdir(parents=True, exist_ok=False)
    dump(output/'protected_sources.json', source_hashes())
    prepare_profiles(output,PROFILES)


def verify(output):
    expected = json.loads((output/'protected_sources.json').read_text())
    current = source_hashes()
    differences = [k for k, v in expected.items() if current.get(k) != v]
    if differences:
        raise RuntimeError('Protected source/config changed: '+str(differences))


def offline(output, names):
    from environment.simulation import simulate
    from settings import Config
    from integration.settings import load_config
    from integration.simulation import run_simulation
    dest = output/'offline'
    dest.mkdir(exist_ok=True)
    for name in names:
        cfg = Config.load(output/'profiles'/name/'config.yaml')
        results = {}
        scenes = {'default': dict(initial_state=cfg.simulation['initial_state'], goal=cfg.simulation['goal']),
                  **cfg.simulation['validation_scenarios']}
        for scene, values in scenes.items():
            try:
                run = simulate(deepcopy(cfg), **values)
                results['stage1_'+scene] = run.summary
            except (ValueError, RuntimeError) as exc:
                results['stage1_'+scene] = dict(reached=False,error=str(exc))
            dump(dest/(name+'.json'), results)
        integrated = load_config(output/'profiles'/name/'integration_config.yaml')
        for scene, values in integrated['scenarios'].items():
            try:
                run = run_simulation(deepcopy(integrated), values)
                results['integrated_'+scene] = run.summary
            except (ValueError, RuntimeError) as exc:
                results['integrated_'+scene] = dict(reached=False,error=str(exc))
        dump(dest/(name+'.json'), results)
        print(json.dumps({'offline':name, 'reached':{k:v['reached'] for k,v in results.items()}},ensure_ascii=False),flush=True)
        verify(output)


def run_trials(output, names, scenarios, repetitions, impaired):
    from view_session import allocate
    domain, port, locks = allocate(ROOT/'runtime_ros/log/view_sessions')
    try:
        for name in names:
            verify(output)
            folder = output/('impaired' if impaired else 'trials')/name
            cmd = [sys.executable, str(ROOT/'sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py'),
                   '--output',str(folder),'--mpc-root',str(output/'profiles'/name),
                   '--speed-limit',str(PROFILES[name][3]),'--repetitions',str(repetitions),
                   '--domain',str(domain),'--port',str(port),'--continue-after-failure',
                   '--scenarios',*scenarios]
            if impaired: cmd += ['--impaired']
            if folder.exists(): cmd += ['--resume']
            print('RUN '+ ' '.join(cmd),flush=True)
            subprocess.run(cmd, check=True, env=dict(os.environ, OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'))
            report(output)
    finally:
        for handle in locks: handle.close()


def read_rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def extra_metrics(trial):
    trace = read_rows(trial/'controller.jsonl')
    raw = read_rows(trial/'recording.jsonl')
    goals = [r['ros'] for r in trace if r.get('event') == 'goal_reached']
    start = next((r['ros'] for r in trace if r.get('event') == 'request'), None)
    end = goals[0] if goals else float('inf')
    states = [r for r in trace if r.get('event') == 'state' and r.get('ros',0) <= end]
    ticks = [r for r in trace if r.get('event') == 'tick' and start is not None and start <= r['ros'] <= end]
    results = [r for r in trace if r.get('event') == 'result' and r['ros'] <= end]
    xy = np.array([[r['x'],r['y']] for r in states])
    omega = np.array([r['omega'] for r in ticks])
    active = omega[np.abs(omega) > .05]
    passing = []
    encounter = None
    # Offline only: source-stamped truth quantifies which side was passed;
    # no truth is fed to the planner or to the live perception visualization.
    truth = [r for r in raw if r['type']=='truth' and r['id']=='r3_a'
             and r.get('stamp_basis')!='clock_at_model_states_receipt']
    truth.sort(key=lambda r:r['stamp'])
    odom = [r for r in raw if r['type']=='odom' and r['stamp'] <= end]
    if truth:
        ts = np.array([r['stamp'] for r in truth])
        tx = np.array([r['position'][0] for r in truth])
        ty = float(np.median([r['position'][1] for r in truth]))
        matched=[r for r in odom if ts[0] <= r['stamp'] <= ts[-1]]
        if matched:
            mt=np.array([r['stamp'] for r in matched])
            robot=np.array([r['position'] for r in matched])
            delta=robot-np.column_stack((np.interp(mt,ts,tx),np.full(len(mt),ty)))
            nearest=int(np.argmin(np.linalg.norm(delta,axis=1)))
            t=mt[nearest];vx=(np.interp(t+.1,ts,tx)-np.interp(t-.1,ts,tx))/.2
            dx=delta[nearest,0]
            side='unclear' if abs(vx)<.03 or abs(dx)<.05 else 'behind' if dx*vx<0 else 'ahead'
            encounter=dict(stamp=float(t),side=side,obstacle_vx=float(vx),relative_x=float(dx))
        for a,b in zip(odom,odom[1:]):
            if a['position'][1] < ty <= b['position'][1]:
                alpha=(ty-a['position'][1])/(b['position'][1]-a['position'][1])
                t=a['stamp']+alpha*(b['stamp']-a['stamp'])
                x=a['position'][0]+alpha*(b['position'][0]-a['position'][0])
                vx=(np.interp(t+.1,ts,tx)-np.interp(t-.1,ts,tx))/.2
                dx=x-np.interp(t,ts,tx)
                side='unclear' if abs(vx)<.03 or abs(dx)<.05 else 'behind' if dx*vx<0 else 'ahead'
                passing.append(dict(stamp=float(t),robot_x=float(x),obstacle_vx=float(vx),side=side))
    reason_counts=dict(Counter(r.get('reason','') for r in ticks))
    event_counts=Counter(r.get('event') for r in trace if start is not None and start <= r.get('ros',0) <= end)
    early=[r for r in states if start is not None and start <= r['ros'] <= start+2.]
    return dict(arrival_after_first_request_s=goals[0]-start if goals and start is not None else None,
                absolute_goal_stamp_s=goals[0] if goals else None,
                lateral_min_m=float(xy[:,0].min()) if len(xy) else None,
                lateral_max_m=float(xy[:,0].max()) if len(xy) else None,
                path_length_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()) if len(xy)>1 else None,
                peak_srm=float(max((r['risk_cost'] for r in results if r.get('risk_cost') is not None),default=0)),
                omega_total_variation=float(np.abs(np.diff(omega)).sum()),
                omega_sign_reversal_fraction=float(np.mean(active[1:]*active[:-1]<0)) if len(active)>1 else 0.,
                tick_reasons=reason_counts,
                event_counts=dict(event_counts),
                early_lateral_abs_max_m=max((abs(r['x']) for r in early),default=None),
                early_speed_at_2s_mps=early[-1]['v'] if early else None,
                accepted_budget_candidates=sum(r.get('accepted') and r.get('fallback_reason')=='budget_candidate' for r in results),
                closest_encounter=encounter,
                passing_events=passing)


def report(output):
    verify(output)
    rows=[]
    for kind in ('trials','impaired'):
        for path in sorted((output/kind).glob('*/*/summary.json')):
            summary=json.loads(path.read_text()); extra=extra_metrics(path.parent)
            dump(path.parent/'behavior_metrics.json',extra)
            profile=path.parent.parent.name
            gaps=[v for v in summary['dynamic_gap_estimate_m'].values() if v is not None]
            rows.append(dict(group=kind,profile=profile,scene=summary['scenario'],trial=path.parent.name,
                reached=summary['goal_reached'],arrival_s=extra['arrival_after_first_request_s'],
                goal_stamp_s=extra['absolute_goal_stamp_s'],
                min_x=extra['lateral_min_m'],max_x=extra['lateral_max_m'],path_length_m=extra['path_length_m'],
                min_cylinder_gap_m=min(gaps) if gaps else None,wall_gap_m=summary['minimum_wall_gap_estimate_m'],
                solve_p95_s=summary['solve_p95_s'],accepted_fraction=summary['acceptance_fraction'],
                failure_stop_count=extra['event_counts'].get('solver_failure_stop',0),
                guard_stop_count=extra['event_counts'].get('safety_guard_stop',0),
                accepted_budget_candidates=extra['accepted_budget_candidates'],
                early_lateral_m=extra['early_lateral_abs_max_m'],early_speed_mps=extra['early_speed_at_2s_mps'],
                peak_srm=extra['peak_srm'],omega_tv=extra['omega_total_variation'],
                omega_reversal_fraction=extra['omega_sign_reversal_fraction'],
                passing_side=extra['passing_events'][0]['side'] if extra['passing_events'] else 'none',
                encounter_side=extra['closest_encounter']['side'] if extra['closest_encounter'] else 'none',
                arrival_clearance_pass=bool(summary['goal_reached'] and gaps and min(gaps)>=.02
                    and summary['minimum_wall_gap_estimate_m'] is not None
                    and summary['minimum_wall_gap_estimate_m']>=.02)))
    dump(output/'comparison.json', rows)
    aggregated=[]
    for group,profile,scene in sorted({(r['group'],r['profile'],r['scene']) for r in rows}):
        subset=[r for r in rows if (r['group'],r['profile'],r['scene'])==(group,profile,scene)]
        arrivals=[r['arrival_s'] for r in subset if r['arrival_s'] is not None]
        gaps=[r['min_cylinder_gap_m'] for r in subset if r['min_cylinder_gap_m'] is not None]
        walls=[r['wall_gap_m'] for r in subset if r['wall_gap_m'] is not None]
        aggregated.append(dict(group=group,profile=profile,scene=scene,n=len(subset),
            passed=sum(r['arrival_clearance_pass'] for r in subset),
            arrival_median_s=float(np.median(arrivals)) if arrivals else None,
            arrival_min_s=min(arrivals) if arrivals else None,arrival_max_s=max(arrivals) if arrivals else None,
            worst_cylinder_gap_m=min(gaps) if gaps else None,worst_wall_gap_m=min(walls) if walls else None,
            worst_solve_p95_s=max((r['solve_p95_s'] for r in subset if r['solve_p95_s'] is not None),default=None),
            max_lateral_m=max((max(abs(r['min_x']),abs(r['max_x'])) for r in subset if r['min_x'] is not None),default=None),
            failure_stop_total=sum(r['failure_stop_count'] for r in subset),
            accepted_budget_candidates_total=sum(r['accepted_budget_candidates'] for r in subset),
            guard_stop_total=sum(r['guard_stop_count'] for r in subset)))
    dump(output/'aggregate.json',aggregated)
    if rows:
        with (output/'comparison.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        def cell(value):
            if value is None:return '—'
            return f'{value:.3f}' if isinstance(value,float) else str(value)
        keys=('profile','scene','trial','arrival_clearance_pass','arrival_s','min_x','max_x',
              'min_cylinder_gap_m','wall_gap_m','solve_p95_s','failure_stop_count','guard_stop_count','passing_side')
        lines=['| '+' | '.join(keys)+' |','| '+' | '.join(['---']*len(keys))+' |']
        lines.extend('| '+' | '.join(cell(r[k]) for k in keys)+' |' for r in rows)
        (output/'comparison_table.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps({'report_trials':len(rows),'output':str(output/'comparison.csv')},ensure_ascii=False),flush=True)


def plot(output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    from evaluate_wall_smoke import occupied_boxes
    dest=output/'figures';dest.mkdir(exist_ok=True)
    colors=dict(baseline='#777777',turn_a='#0072b2',turn_b='#d55e00',turn_mid='#7b3294',
                turn_a_goal06='#009e73',speed025='#cc79a7',speed060='#e6ab02')
    rows=json.loads((output/'comparison.json').read_text())
    fig,axes=plt.subplots(1,4,figsize=(15,5),sharey=True,constrained_layout=True)
    for ax,scene in zip(axes,('crossing','mixed','dual','occlusion')):
        for name in PROFILES:
            for trial in sorted((output/'trials'/name).glob(scene+'_*')):
                if not (trial/'summary.json').exists():continue
                trace=read_rows(trial/'controller.jsonl')
                states=[r for r in trace if r.get('event')=='state']
                if not states:continue
                xy=np.array([[r['x'],r['y']] for r in states])
                first=trial.name.endswith('_01')
                ax.plot(xy[:,0],xy[:,1],label=name if first else None,color=colors[name],
                        lw=1.8 if first else 1.,alpha=1. if first else .35)
        grid=np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt')
        for x0,y0,x1,y1 in occupied_boxes(grid):
            if x1>=-3.5 and x0<=3.5 and y1>=-1.6 and y0<=5.1:
                ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fc='#cbd0d4',ec='#969fa5',lw=.4,zorder=-2))
        ax.scatter([0],[4],marker='*',color='#009e00',s=100,zorder=4)
        ax.scatter([0],[-1],marker='o',color='black',s=25,zorder=4)
        if scene!='occlusion': ax.plot([-1.1,1.8],[1.2,1.2],'r:',lw=1,label='cylinder route')
        if scene=='dual': ax.plot([-1.1,1.8],[3.3,3.3],'r:',lw=1)
        if scene=='mixed': ax.add_patch(plt.Circle((1.4,0),.2,color='#e69f00'))
        ax.set(xlim=(-3.5,3.5),ylim=(-1.6,5.1),title=scene,xlabel='world x (m)')
        ax.set_aspect('equal');ax.grid(alpha=.2)
    axes[0].set_ylabel('world y (m)')
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='upper center',bbox_to_anchor=(.5,-.01),ncol=4)
    fig.savefig(dest/'four_scene_paths.png',dpi=170,bbox_inches='tight');plt.close(fig)
    fig,axes=plt.subplots(3,1,figsize=(11,9),sharex=True,constrained_layout=True)
    for name in PROFILES:
        trial=output/'trials'/name/'crossing_01'
        if not (trial/'summary.json').exists():continue
        trace=read_rows(trial/'controller.jsonl')
        start=next((r['ros'] for r in trace if r.get('event')=='request'),None)
        if start is None:continue
        states=[r for r in trace if r.get('event')=='state' and r['ros']>=start]
        results=[r for r in trace if r.get('event')=='result' and r.get('risk_cost') is not None]
        t=np.array([r['ros']-start for r in states])
        axes[0].plot(t,[r['x'] for r in states],label=name,color=colors[name])
        axes[1].plot(t,[r['v'] for r in states],color=colors[name])
        axes[2].plot([r['ros']-start for r in results],[r['risk_cost'] for r in results],color=colors[name],alpha=.8)
    for ax,label in zip(axes,('Lateral x (m)','Measured speed (m/s)','Plan SRM sum')):
        ax.set_ylabel(label);ax.grid(alpha=.25)
    axes[0].legend(ncol=3);axes[-1].set_xlabel('Time since first MPC request (s)')
    fig.suptitle('Crossing: measured motion and prediction risk')
    fig.savefig(dest/'crossing_motion_risk.png',dpi=170);plt.close(fig)
    fig,ax=plt.subplots(figsize=(7,5),constrained_layout=True)
    ax.add_patch(plt.Circle((0,4),.1,fill=False,color='#009e00',ls='--',label='original 0.10 m tolerance'))
    ax.scatter([0],[4],marker='*',color='#009e00',s=100)
    for name in PROFILES:
        trial=output/'trials'/name/'crossing_01'
        if not (trial/'summary.json').exists():continue
        states=[r for r in read_rows(trial/'controller.jsonl') if r.get('event')=='state']
        if not states:continue
        reached=json.loads((trial/'summary.json').read_text())['goal_reached']
        ax.scatter([states[-1]['x']],[states[-1]['y']],color=colors[name],s=55,
                   marker='o' if reached else 'x',label=name+(' (timeout)' if not reached else ''))
    ax.set(xlim=(-.16,.25),ylim=(3.84,4.16),xlabel='world x (m)',ylabel='world y (m)',
           title='Crossing: final position, trial 01')
    ax.set_aspect('equal');ax.grid(alpha=.25)
    ax.legend(loc='upper left',bbox_to_anchor=(1.02,1.))
    fig.savefig(dest/'crossing_goal_detail.png',dpi=170,bbox_inches='tight');plt.close(fig)
    dump(output/'protected_sources_verified.json',dict(unchanged=True,sha256=source_hashes()))
    analysis_files=[Path(__file__),ROOT/'sa_srm_mpc_ros/tools/run_wall_smoke.py',
                    ROOT/'sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py',
                    ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_smoke.py',
                    ROOT/'sa_srm_mpc_ros/tools/evaluate_wall_dynamic.py']
    dump(output/'analysis_sources_sha256.json',{
        str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in analysis_files})


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('phase',choices=('prepare','offline','run','report','plot'))
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--profiles',nargs='+',choices=PROFILES,default=['baseline','turn_a','turn_b'])
    p.add_argument('--scenarios',nargs='+',choices=('crossing','mixed','dual','occlusion'),default=['crossing','mixed','dual','occlusion'])
    p.add_argument('--repetitions',type=int,default=1)
    p.add_argument('--impaired',action='store_true')
    args=p.parse_args();output=args.output.resolve()
    if args.phase=='prepare': prepare(output)
    elif args.phase=='offline': verify(output);offline(output,args.profiles)
    elif args.phase=='run': run_trials(output,args.profiles,args.scenarios,args.repetitions,args.impaired)
    elif args.phase=='plot': verify(output);plot(output)
    else: report(output)


if __name__=='__main__': main()
