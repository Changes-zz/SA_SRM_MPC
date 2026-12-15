#!/usr/bin/env python3
"""Build Exp 90 outputs from canonical metrics; refuse to imply incomplete data are complete."""
import csv, json, math, sys
from pathlib import Path
import numpy as np
from scipy.stats import wilcoxon
from run_benchmark import METHODS, SEEDS
import argparse
from posthoc_hold import compute_metrics as hold_metrics
ROOT=Path(__file__).resolve().parents[2]; OUT=Path(__file__).resolve().parent

from posthoc_metrics import read_jsonl

def numeric(v): return isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v)
def csvout(name,rows):
    if not rows: return
    with (OUT/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys()); w.writeheader(); w.writerows(rows)
def values(rows,key): return [r[key] for r in rows if numeric(r.get(key))]
def avg(rows,key):
    v=values(rows,key); return float(np.mean(v)) if v else None
def sd(rows,key):
    v=values(rows,key); return float(np.std(v,ddof=1)) if len(v)>1 else None
def aggregate(rows):
    arrivals=[r for r in rows if r.get('goal_reached') is True]
    result=dict(trials=len(rows),safe_arrivals=sum(r.get('safe_arrival') is True for r in rows),collisions=sum(r.get('collision') is True for r in rows),timeouts=sum(r.get('timed_out') is True for r in rows))
    for key in ('arrival_s','worst_cylinder_gap_m','posthoc_risk_integral','crossing_yaw_deg','low_speed_s','slsqp_success_rate','worker_p95_ms'):
        rr=arrivals if key=='arrival_s' else rows
        result['mean_'+key]=avg(rr,key); result['std_'+key]=sd(rr,key)
    v=values(arrivals,'arrival_s'); result['median_arrival_s']=float(np.median(v)) if v else None
    for key,fn in [('worst_cylinder_gap_m',min),('worst_wall_gap_m',min),('worker_p95_ms',max)]:
        v=values(rows,key); result[('max_' if fn is max else 'worst_')+key]=fn(v) if v else None
    return result

def extract(source, source_name):
    rows=[]; traces={}
    for e in (json.loads(line) for line in (source/'execution.jsonl').read_text().splitlines() if line.strip()) if (source/'execution.jsonl').exists() else []:
        if e['runner_exit'] != 0 or e.get('evaluate_exit') != 0 or e.get('posthoc_exit') != 0: continue
        method=e['method']; scenario=e['scenario']; condition=e['condition']; base=e['base']; d=source/'trials'/e['attempt']
        def read(name): return json.loads((d/name).read_text()) if (d/name).exists() else {}
        m=read('posthoc_metrics.json'); summary=read('summary.json'); outcome=read('outcome.json').get('outcome')
        trace, terr=read_jsonl(d/'controller.jsonl'); recording, rerr=read_jsonl(d/'recording.jsonl')
        pre_cg=m.get('min_circle_gap_m'); pre_wg=m.get('min_wall_gap_m'); pre_safe=m.get('safe_arrival')
        if scenario == 'occlusion' and m:
            h=read('posthoc_hold_metrics.json') or hold_metrics(d)
            m['min_circle_gap_m']=h.get('min_circle_gap_m'); m['min_wall_gap_m']=h.get('min_wall_gap_m')
            m['safe_arrival']=bool(pre_safe and h.get('safe_arrival'))
            v=m.setdefault('validity',{}); hv=h.get('validity',{})
            for k in ('trajectory_complete','truth_complete','risk_complete','wall_geometry_available'): v[k]=bool(v.get(k) and hv.get(k))
            v['errors']=v.get('errors',[])+hv.get('errors',[])
        valid=m.get('validity',{}); supported=bool(valid.get('trajectory_complete') and valid.get('truth_complete') and valid.get('wall_geometry_available') and not valid.get('errors')) if m else None
        cg=m.get('min_circle_gap_m'); wg=m.get('min_wall_gap_m'); gaps=numeric(cg) and numeric(wg)
        collision=(min(cg,wg)<0) if gaps and (supported or min(cg,wg)<0) else None
        near=(0<=min(cg,wg)<.02) if gaps and supported else None
        reached=m.get('successful_arrival') if m else None
        safe=bool(reached and supported and cg>=.02 and wg>=.02) if gaps and supported is not None else None
        if scenario == 'occlusion' and gaps and supported:
            collision=min(cg,wg)<0; near=0<=min(cg,wg)<.02; safe=m.get('safe_arrival')
        if m and safe != m.get('safe_arrival') and safe is not None: raise RuntimeError('Canonical safety mismatch: '+base)
        result=[r for r in trace if r.get('event')=='result']
        elapsed=[r['elapsed']*1000 for r in result if numeric(r.get('elapsed'))]
        ticks=[r for r in trace if r.get('event')=='watchdog_tick' and all(numeric(r.get(k)) for k in ('ros','steady')) and m.get('first_request_ros') is not None and r['ros']>=m['first_request_ros']]
        active_rtf=(ticks[-1]['ros']-ticks[0]['ros'])/(ticks[-1]['steady']-ticks[0]['steady']) if len(ticks)>1 and ticks[-1]['steady']>ticks[0]['steady'] else None
        od=[r for r in recording if r.get('type')=='odom' and numeric(r.get('stamp')) and m.get('first_request_ros') is not None and r['stamp']>=m['first_request_ros'] and (m.get('goal_stamp_ros') is None or r['stamp']<=m['goal_stamp_ros'])]
        pre=[]
        for r in od:
            if r['position'][1]>1.2: break
            pre.append(r)
        yaw=max((math.degrees(math.atan2(math.sin(r['yaw']-math.pi/2),math.cos(r['yaw']-math.pi/2))) for r in pre if numeric(r.get('yaw'))),default=None) if scenario=='crossing' else None
        row=dict(method=method,scenario=scenario,condition=condition,attempt=e['attempt'] if e else None,
            evaluation_complete=bool(m and summary and e and e.get('evaluate_exit')==0 and e.get('posthoc_exit')==0),
            truth_supported=supported,safe_arrival=safe,goal_reached=reached,goal_event=m.get('arrived_event') if m else None,collision=collision,near_miss=near,
            timed_out=(outcome=='timed_out') if outcome else None, outcome=outcome,
            arrival_s=m.get('arrival_s'),path_length_m=m.get('path_length_m'),worst_cylinder_gap_m=cg,worst_wall_gap_m=wg,
            posthoc_risk_integral=m.get('posthoc_risk_integral'),posthoc_risk_max=m.get('posthoc_risk_peak'),
            low_speed_s=m.get('low_speed_duration_s'),accel_jitter_rms=m.get('acceleration_jitter_rms_mps3'),crossing_yaw_deg=yaw,
            slsqp_success_rate=m.get('raw_slsqp_success_fraction'), slsqp_success_basis=m.get('raw_slsqp_success_basis'),
            accepted_rate=m.get('acceptance_fraction'),worker_mean_ms=float(np.mean(elapsed)) if elapsed else None,
            worker_p95_ms=m.get('worker_p95_ms'),worker_max_ms=m.get('worker_max_ms'),
            retained_plan_recheck_rejected_count=sum(r.get('event')=='retained_plan_recheck_rejected' for r in trace) if trace else None,
            rtf=active_rtf, evaluator_rtf=m.get('rtf'),runner_exit=e['runner_exit'] if e else None)
        row['pre_goal_cylinder_gap_m']=pre_cg; row['pre_goal_wall_gap_m']=pre_wg; row['validity']=valid
        row['scan_seed'] = e['scan_seed']; row['source'] = source_name; row['trial_dir']=str(d)
        rows.append(row); traces[base]=recording
    return rows,traces

def main():
    global OUT
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exp89-dir',type=Path,default=ROOT/'results/89_risk_measure_comparison')
    parser.add_argument('--exp90-dir',type=Path,default=ROOT/'results/90_multiseed_and_stress_comparison')
    parser.add_argument('--exp91-dir',type=Path,default=ROOT/'results/91_occlusion_risk_comparison')
    parser.add_argument('--out',type=Path,default=ROOT/'paper_results/risk_comparison')
    parser.add_argument('--allow-missing-occlusion',action='store_true')
    args=parser.parse_args(); OUT=args.out; OUT.mkdir(parents=True,exist_ok=True)
    new,traces=extract(args.exp90_dir,'exp90')
    occlusion,_=extract(args.exp91_dir,'exp91')
    if len(occlusion) != 30 and not args.allow_missing_occlusion: raise RuntimeError(f'Exp 91 incomplete: {len(occlusion)}/30; use --allow-missing-occlusion')
    if len(occlusion) not in (0,30): raise RuntimeError('Partial occlusion data; refusing mixed coverage')
    original=json.loads((args.exp89_dir/'trial_metrics.json').read_text())
    for r in original:
        r['scan_seed']=1 if r['condition']=='nominal' else SEEDS[r['scenario']]; r['source']='exp89'; r['trial_dir']=str(args.exp89_dir/'trials'/r['attempt'])
    standard=original+[r for r in new if r['condition']=='impaired']+occlusion; stress=[r for r in new if r['condition']=='stress']; audit=[r for r in new if r['condition']=='audit']
    # Normalize field order and schema across versions before CSV output.
    keys=list(dict.fromkeys(k for r in standard+stress+audit for k in r))
    standard=[{k:r.get(k) for k in keys} for r in standard]; stress=[{k:r.get(k) for k in keys} for r in stress]; audit=[{k:r.get(k) for k in keys} for r in audit]
    csvout('standard_trials.csv',standard); (OUT/'standard_trials.json').write_text(json.dumps(standard,indent=2,allow_nan=False)+'\n')
    csvout('stress_trials.csv',stress)
    sm=[dict(method=m,condition=c,**aggregate([r for r in standard if r['method']==m and (c=='all' or r['condition']==c)])) for m in METHODS for c in ('all','nominal','impaired')]
    ss=[dict(scenario=s,method=m,**aggregate([r for r in standard if r['method']==m and r['scenario']==s])) for s in (SEEDS if occlusion else list(SEEDS)[:3]) for m in METHODS]
    st=[dict(method=m,**aggregate([r for r in stress if r['method']==m])) for m in METHODS]
    csvout('summary_by_method.csv',sm); csvout('summary_by_scenario.csv',ss); csvout('stress_summary_by_method.csv',st)
    metrics=('arrival_s','worst_cylinder_gap_m','posthoc_risk_integral','low_speed_s','worker_p95_ms'); stats=[]
    for subset in (('all','impaired','occlusion') if occlusion else ('all','impaired')):
      for metric in metrics:
       group=[]
       for method in METHODS[1:]:
        a={(r['scenario'],r['condition'],r['scan_seed']):r for r in standard if r['method']==METHODS[0] and (subset=='all' or (subset=='occlusion' and r['scenario']=='occlusion') or r['condition']==subset)}
        b={(r['scenario'],r['condition'],r['scan_seed']):r for r in standard if r['method']==method and (subset=='all' or (subset=='occlusion' and r['scenario']=='occlusion') or r['condition']==subset)}
        pairs=[(a[k],b[k]) for k in sorted(a.keys() & b.keys())]
        valid=[(x[metric],y[metric]) for x,y in pairs if numeric(x.get(metric)) and numeric(y.get(metric)) and (metric!='arrival_s' or (x.get('goal_reached') is True and y.get('goal_reached') is True))]
        diffs=np.array([x-y for x,y in valid]); p=(1.0 if np.all(diffs==0) else float(wilcoxon(diffs,alternative='two-sided').pvalue)) if len(diffs) else None
        group.append(dict(subset=subset,metric=metric,baseline=method,matched_cells=len(pairs),n_pairs=len(diffs),median_diff=float(np.median(diffs)) if len(diffs) else None,p_raw=p,p_holm=None,sa_timeouts=sum(x.get('timed_out') is True for x,y in pairs),baseline_timeouts=sum(y.get('timed_out') is True for x,y in pairs),sa_collisions=sum(x.get('collision') is True for x,y in pairs),baseline_collisions=sum(y.get('collision') is True for x,y in pairs)))
       valid_p=sorted((r for r in group if r['p_raw'] is not None),key=lambda r:r['p_raw']); prev=0
       for i,r in enumerate(valid_p): prev=max(prev,min(1,(len(valid_p)-i)*r['p_raw'])); r['p_holm']=prev
       stats.extend(group)
    csvout('paired_stats_vs_sa_srm.csv',stats)
    complete=len(standard)==(120 if occlusion else 90) and len(stress)==18 and len(audit)==1 and all(r['evaluation_complete'] and r['truth_supported'] for r in standard+stress+audit)
    from publication import plots, report
    if complete:
        expected_standard={(m,s,c,seed) for m in METHODS for s,first in SEEDS.items() if (occlusion or s != 'occlusion') for c,seed in [('nominal',1)]+[('impaired',v) for v in range(first,first+4)]}
        expected_stress={(m,s,'stress',first+1000) for m in METHODS for s,first in SEEDS.items() if s != 'occlusion'}
        key=lambda r:(r['method'],r['scenario'],r['condition'],r['scan_seed'])
        if {key(r) for r in standard} != expected_standard or {key(r) for r in stress} != expected_stress:
            raise RuntimeError('Duplicate or missing experimental cells')
        for r in standard+stress+audit:
            d=Path(r['trial_dir'])
            for name in ('summary.json','posthoc_metrics.json'):
                data=json.loads((d/name).read_text())
                if not isinstance(data,dict) or not data: raise ValueError(f'Invalid {d/name}')
            valid=json.loads((d/'posthoc_metrics.json').read_text()).get('validity',{})
            if not (valid.get('trajectory_complete') and valid.get('truth_complete') and valid.get('risk_complete') and valid.get('wall_geometry_available') and not valid.get('errors')):
                raise ValueError(f'Unsupported truth: {d}')
        plots(standard,stress,OUT,ROOT,read_jsonl)
    report(standard,stress,audit,stats,OUT,complete)
    print(f'Standard {len(standard)}/{120 if occlusion else 90}; stress {len(stress)}/18; audit {len(audit)}/1; full truth support: {complete}')
if __name__=='__main__': main()
