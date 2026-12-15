"""Publication plots and evidence-backed report for Exp 90."""
import math
import json
from collections import defaultdict
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle, Circle
from run_benchmark import METHODS, SEEDS

LABELS=['SA-SRM','Gaussian VaR','Scenario polygon','SAA-CVaR','DR-CVaR .95','DR-CVaR .80']
COLORS=['#0072B2','#E69F00','#009E73','#CC79A7','#D55E00','#332288']
MARKERS=['o','s','^','D','P','v']

def mean(r,k):
    v=[x[k] for x in r if isinstance(x.get(k),(int,float)) and math.isfinite(x[k])]; return np.mean(v) if v else np.nan
def std(r,k):
    v=[x[k] for x in r if isinstance(x.get(k),(int,float)) and math.isfinite(x[k])]; return np.std(v,ddof=1) if len(v)>1 else np.nan
def arrivals(r): return [x for x in r if x.get('goal_reached') is True]
def ntrue(r,k): return sum(x.get(k) is True for x in r)
def finite(v): return isinstance(v,(int,float)) and math.isfinite(v)
def f(v,prec=2): return f'{v:.{prec}f}' if finite(v) else '—'
def pm(r,k): return f'{f(mean(r,k))} ± {f(std(r,k))}'
def legend(): return [Line2D([0],[0],color=c,marker=m,lw=2,label=l) for c,m,l in zip(COLORS,MARKERS,LABELS)]
def setup():
    plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.titlesize':11,'axes.labelsize':10,'axes.spines.top':False,'axes.spines.right':False,'savefig.facecolor':'white','figure.facecolor':'white','axes.grid':True,'grid.alpha':.18,'grid.linewidth':.6})
def save(fig,path): fig.savefig(path,dpi=220,facecolor='white'); plt.close(fig)

def plots(standard, stress, out, root, read_jsonl):
    setup(); dest=out/'figures'; dest.mkdir(exist_ok=True)
    # Explicit top margin reserves space for the legend, outside every axes.
    fig,axs=plt.subplots(2,2,figsize=(14,9)); fig.subplots_adjust(left=.07,right=.98,bottom=.10,top=.84,hspace=.43,wspace=.25)
    fig.legend(handles=legend(),loc='upper center',bbox_to_anchor=(.5,.985),ncol=3,frameon=False,fontsize=9)
    rng=np.random.default_rng(20261212)
    specs=[('arrival_s','(a) Arrival time among arrivals (s)'),('worst_cylinder_gap_m','(b) Minimum cylinder surface gap (m)'),('posthoc_risk_integral','(c) Post-hoc truth risk integral'),('worker_p95_ms','(d) Worker P95 compute time (ms)')]
    for ax,(key,title) in zip(axs.flat,specs):
        for i,(method,color) in enumerate(zip(METHODS,COLORS)):
            rr=[r for r in standard if r['method']==method]; selected=arrivals(rr) if key=='arrival_s' else rr
            yy=[r[key] for r in selected if finite(r.get(key))]
            if yy:
                ax.boxplot([yy],positions=[i],widths=.52,patch_artist=True,showfliers=False,boxprops={'facecolor':color,'alpha':.22,'edgecolor':color},medianprops={'color':color,'linewidth':1.8},whiskerprops={'color':color},capprops={'color':color})
                ax.scatter(i+rng.uniform(-.18,.18,len(yy)),yy,s=18,color=color,alpha=.75,edgecolors='white',linewidths=.25,zorder=3)
            if key=='arrival_s': ax.text(i,1.03,f"T:{ntrue(rr,'timed_out')} C:{ntrue(rr,'collision')}",transform=ax.get_xaxis_transform(),ha='center',va='bottom',fontsize=8,color='#333333',clip_on=False)
        ax.set_title(title,loc='left',pad=20 if key=='arrival_s' else 8); ax.set_xticks(range(6),LABELS,rotation=22,ha='right',fontsize=8)
        if key=='worst_cylinder_gap_m':
            ax.axhline(0,color='#B2182B',ls='--',lw=1.2); ax.axhline(.02,color='#D08000',ls=':',lw=1.5)
            ax.text(.99,.04,'0 collision · 0.02 m safety gate',transform=ax.transAxes,ha='right',fontsize=8,color='#874900',bbox=dict(facecolor='white',edgecolor='none',alpha=.8))
        if key=='worker_p95_ms': ax.axhline(85,color='#B2182B',ls='--',lw=1.2); ax.text(.99,85,' 85 ms budget',transform=ax.get_yaxis_transform(),ha='right',va='bottom',fontsize=8,color='#B2182B')
    save(fig,dest/'fig1_multiseed_distributions.png')

    fig,axs=plt.subplots(1,2,figsize=(16,5.5)); fig.subplots_adjust(left=.06,right=.86,bottom=.15,top=.78,wspace=.55)
    fig.legend(handles=legend(),loc='upper center',bbox_to_anchor=(.5,.99),ncol=3,frameon=False)
    for i,(m,c,mark) in enumerate(zip(METHODS,COLORS,MARKERS)):
        rr=[r for r in standard if r['method']==m]; ar=arrivals(rr); x=mean(ar,'arrival_s'); xerr=std(ar,'arrival_s'); safe=ntrue(rr,'safe_arrival')
        for ax,key in zip(axs,('worst_cylinder_gap_m','posthoc_risk_integral')):
            y=mean(rr,key); err=std(rr,key); ax.errorbar(x,y,xerr=xerr,yerr=err,color=c,marker=mark,ms=7,capsize=3,lw=1.2,linestyle='none',zorder=3)
            offsets = ([(-35,-17),(-37,8),(5,5),(9,8),(5,5),(5,5)] if key=='worst_cylinder_gap_m' else [(5,9),(-37,-17),(5,5),(8,-13),(5,5),(5,5)])
            ax.annotate(f'{LABELS[i]}: {safe}/{len(rr)}', xy=(x,y), xytext=(1.02, .95-i*.095), textcoords='axes fraction', fontsize=7, color=c, va='top', arrowprops=dict(arrowstyle='-',color=c,lw=.5,alpha=.7), clip_on=False)
            if key=='worst_cylinder_gap_m':
                worst=min(r[key] for r in rr if finite(r.get(key))); ax.scatter(x,worst,marker='x',color=c,s=45,zorder=4); ax.plot([x,x],[worst,y],color=c,alpha=.4,ls=':')
    axs[0].axhline(0,color='#B2182B',ls='--',lw=.9); axs[0].set(title='(a) Clearance and efficiency',xlabel='Mean arrival time on arrivals (s)',ylabel='Cylinder surface gap (m)')
    axs[0].text(.02,.02,'× = worst gap; error bars = ±1 SD',transform=axs[0].transAxes,fontsize=8,va='bottom')
    axs[1].set(title='(b) Truth risk and efficiency',xlabel='Mean arrival time on arrivals (s)',ylabel='Mean post-hoc truth risk integral')
    save(fig,dest/'fig2_pareto_standard.png')

    fig,axs=plt.subplots(1,3,figsize=(15,5.2)); fig.subplots_adjust(left=.065,right=.97,bottom=.24,top=.78,wspace=.34)
    fig.legend(handles=legend(),loc='upper center',bbox_to_anchor=(.5,.99),ncol=3,frameon=False)
    for m,c,mark in zip(METHODS,COLORS,MARKERS):
        groups=[[r for r in standard if r['method']==m and r['condition']==k] for k in ('nominal','impaired')]+[[r for r in stress if r['method']==m]]
        ys=[[100*ntrue(g,'safe_arrival')/len(g) if g else np.nan for g in groups], [mean(arrivals(g),'arrival_s') for g in groups], [min((r['worst_cylinder_gap_m'] for r in g if finite(r.get('worst_cylinder_gap_m'))),default=np.nan) for g in groups]]
        for ax,y in zip(axs,ys): ax.plot(range(3),y,color=c,marker=mark,lw=1.7,ms=5)
    for ax,title,ylabel in zip(axs,['(a) Safe arrival','(b) Arrival time','(c) Worst cylinder gap'],['Safe arrival rate (%)','Mean arrival on arrivals (s)','Worst cylinder surface gap (m)']):
        ax.set_title(title,loc='left'); ax.set_ylabel(ylabel); ax.set_xticks(range(3),[f'Nominal\n(n={len(groups[0])})',f'Standard impaired\n0.01 m / 0.05 s\n(n={len(groups[1])})',f'Stress impaired\n0.04 m / 0.12 s\n(n={len(groups[2])})'],fontsize=7.5); ax.set_xlim(-.3,2.3)
    axs[0].set_ylim(-5,105); axs[2].axhline(0,color='#B2182B',ls='--',lw=1.1)
    save(fig,dest/'fig3_degradation_curve.png')

    import sys
    sys.path.insert(0,str(root/'sa_srm_mpc_ros/tools'))
    from evaluate_wall_smoke import occupied_boxes
    boxes=occupied_boxes(np.loadtxt(root/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int))
    extra=[Patch(facecolor='.80',label='Wall'),Line2D([0],[0],color='.45',ls='--',label='Obstacle path'),Line2D([0],[0],marker='o',color='.45',ls='',label='Static obstacle'),Line2D([0],[0],marker='*',color='#228833',ls='',markersize=9,label='Start'),Line2D([0],[0],marker='*',color='black',ls='',markersize=9,label='Goal'),Line2D([0],[0],marker='x',color='#CC0000',ls='',markersize=7,label='Collision (approx.)')]
    for cond in ('impaired','stress'):
      scenarios=[sc for sc in SEEDS if (cond=='impaired' and any(r['scenario']==sc for r in standard)) or (cond=='stress' and sc!='occlusion')]
      fig,axs=plt.subplots(1,len(scenarios),figsize=(4.5*len(scenarios),6)); fig.subplots_adjust(left=.04,right=.98,bottom=.10,top=.75,wspace=.17)
      fig.legend(handles=legend()+extra,loc='upper center',bbox_to_anchor=(.5,.99),ncol=4,frameon=False,fontsize=8)
      for col,scenario in enumerate(scenarios):
        ax=axs[col]
        for x1,y1,x2,y2 in boxes:
            if x2>=-3 and x1<=3 and y2>=-2 and y1<=5: ax.add_patch(Rectangle((x1,y1),x2-x1,y2-y1,facecolor='.82',lw=0,zorder=0))
        for method,color in zip(METHODS,COLORS):
            source=standard if cond=='impaired' else stress; seed=SEEDS[scenario]+(1000 if cond=='stress' else 0)
            r=next(x for x in source if x['method']==method and x['scenario']==scenario and x['condition']==cond and x['scan_seed']==seed)
            d=Path(r['trial_dir'])
            rec,errors=read_jsonl(d/'recording.jsonl')
            if errors: raise ValueError(f'Invalid recording {d}: {errors}')
            metrics=json.loads((d/'posthoc_metrics.json').read_text()); start=metrics.get('first_request_ros'); end=metrics.get('goal_stamp_ros')
            od=[x for x in rec if x.get('type')=='odom' and finite(x.get('stamp')) and (start is None or x['stamp']>=start) and (end is None or x['stamp']<=end)]; xy=np.array([x['position'][:2] for x in od]); ts=np.array([x['stamp'] for x in od])
            if not len(xy): raise ValueError(f'Missing odometry: {d}')
            ax.plot(xy[:,0],xy[:,1],color=color,lw=1.2,alpha=.9)
            byid=defaultdict(list)
            for t in rec:
                if t.get('type')=='truth' and t.get('frame')=='world' and finite(t.get('stamp')): byid[t.get('id')].append(t)
            nearest=(float('inf'),None)
            for oid,seq in byid.items():
                seq.sort(key=lambda t:t['stamp']); tt=np.array([t['stamp'] for t in seq]); pos=np.array([t['position'][:2] for t in seq])
                if oid=='r3_static': ax.add_patch(Circle(pos[0],.2,facecolor='.4',edgecolor='white',lw=.4,alpha=.4,zorder=1))
                else: ax.plot(pos[:,0],pos[:,1],color='.40',alpha=.14,lw=.8,ls='--')
                if len(tt)<2: continue
                idx=np.searchsorted(tt,ts); mask=(idx>0)&(idx<len(tt)); ii=np.flatnonzero(mask); j=idx[ii]; mask2=(tt[j]-tt[j-1]>0)&(tt[j]-tt[j-1]<=.25); ii=ii[mask2]; j=j[mask2]
                if len(ii):
                    frac=((ts[ii]-tt[j-1])/(tt[j]-tt[j-1]))[:,None]; obs=pos[j-1]+frac*(pos[j]-pos[j-1]); dist=np.linalg.norm(xy[ii]-obs,axis=1); k=np.argmin(dist)
                    if dist[k]<nearest[0]: nearest=(dist[k],xy[ii[k]])
            if r['collision']:
                if r['worst_cylinder_gap_m']<0 and nearest[1] is not None: ax.scatter(*nearest[1],c='#CC0000',marker='x',s=65,lw=2,zorder=6)
                if r['worst_wall_gap_m']<0:
                    near=np.minimum.reduce([np.linalg.norm(xy-np.clip(xy,b[:2],b[2:]),axis=1) for b in boxes]); ax.scatter(*xy[np.argmin(near)],c='#CC0000',marker='x',s=65,lw=2,zorder=6)
        ax.scatter([0,0],[-1,4],marker='*',c=['#228833','black'],s=85,zorder=5); ax.set(xlim=(-3,3),ylim=(-2,5),xlabel='x (m)',ylabel='y (m)',title=f"{'Standard impaired' if cond=='impaired' else 'Stress impaired'} · {scenario} · seed {SEEDS[scenario]+(1000 if cond=='stress' else 0)}"); ax.set_aspect('equal')
      save(fig,dest/('fig4_trajectories_standard_4scenes.png' if cond=='impaired' else 'fig5_trajectories_stress_3scenes.png'))

def report(standard,stress,audit,stats,out,complete):
    lines=['# Five risk-measure baselines compared with SA_SRM_MPC', '', f'**Coverage:** {len(standard)}/120 standard trials, {len(stress)}/18 stress trials, and {len(audit)}/1 independent timing audit. '+('All included trials have complete supported truth. ' + ('Occlusion is not yet included.' if not any(r["scenario"]=="occlusion" for r in standard) else '') if complete else '**Incomplete: do not interpret as the full benchmark.**'), '', 'The standard design comprises six implementations and the available scenarios, and five matched cells per scenario: one nominal run (seed 1) and four impaired seeds (4401–4404, 4501–4504, 4601–4604, or 4701–4704). Standard impairment is 0.01 m scan noise and 0.05 s delay. Stress uses 0.04 m and 0.12 s with one distinct seed per scenario (5401, 5501, 5601). All use scene1, motion mode, 90 s limit, and 0.28 m/s speed limit. The additional Groot repeat is a timing audit, excluded from standard and stress comparisons.', '', 'Safe arrival requires a truth-confirmed goal, complete trajectory and obstacle truth, and at least 0.02 m cylinder and wall surface clearance. Collision means either clearance is negative; near-miss means the smallest clearance is nonnegative but below 0.02 m. A collision and a timeout can occur in the same trial. Arrival means and SDs use all truth-confirmed arrivals, including arrivals with a collision; they exclude timeouts. Risk integrals cover the executed trajectory and are not normalized by duration. SDs are sample SDs (n − 1).', '', '## Combined standard and stress headline', '', '| Method | Standard safe | Stress safe | Combined safe | Collisions | Timeouts | Arrival mean ± SD (s) | Worst cylinder gap (m) | Mean / max trial worker P95 (ms) |', '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for m in METHODS:
        a=[r for r in standard if r['method']==m]; b=[r for r in stress if r['method']==m]; rr=a+b
        worst=min((r['worst_cylinder_gap_m'] for r in rr if finite(r.get('worst_cylinder_gap_m'))),default=None); mx=max((r['worker_p95_ms'] for r in rr if finite(r.get('worker_p95_ms'))),default=None)
        lines.append(f"| {m} | {ntrue(a,'safe_arrival')}/{len(a)} | {ntrue(b,'safe_arrival')}/{len(b)} | {ntrue(rr,'safe_arrival')}/{len(rr)} | {ntrue(rr,'collision')} | {ntrue(rr,'timed_out')} | {pm(arrivals(rr),'arrival_s')} | {f(worst,3)} | {f(mean(rr,'worker_p95_ms'))} / {f(mx)} |")
    lines += ['', '## Standard: all, nominal, and impaired', '', 'Counts vary with the number of completed scenarios. Gap columns are surface clearances; wall and cylinder worst values are separate. Crossing yaw is computed only in crossing runs and uses the maximum signed angle before y = 1.2 m; values near ±180° are sensitive to angle wrapping.', '', '| Method | Regime | Safe | C / T | Arrival mean ± SD; median (s) | Cylinder mean ± SD; worst (m) | Worst wall (m) | Truth risk mean ± SD | Crossing yaw mean ± SD (°) | Low-speed mean ± SD (s) | Mean SLSQP success (%) | Worker P95 mean / max (ms) |', '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for m in METHODS:
      for cond in ('all','nominal','impaired'):
        rr=[r for r in standard if r['method']==m and (cond=='all' or r['condition']==cond)]; ar=arrivals(rr); v=[r['arrival_s'] for r in ar if finite(r.get('arrival_s'))]; med=np.median(v) if v else None
        cg=min((r['worst_cylinder_gap_m'] for r in rr if finite(r.get('worst_cylinder_gap_m'))),default=None); wg=min((r['worst_wall_gap_m'] for r in rr if finite(r.get('worst_wall_gap_m'))),default=None); mx=max((r['worker_p95_ms'] for r in rr if finite(r.get('worker_p95_ms'))),default=None)
        success=mean(rr,'slsqp_success_rate')*100
        lines.append(f"| {m} | {cond} | {ntrue(rr,'safe_arrival')}/{len(rr)} | {ntrue(rr,'collision')} / {ntrue(rr,'timed_out')} | {pm(ar,'arrival_s')}; {f(med)} | {pm(rr,'worst_cylinder_gap_m')}; {f(cg,3)} | {f(wg,3)} | {pm(rr,'posthoc_risk_integral')} | {pm(rr,'crossing_yaw_deg')} | {pm(rr,'low_speed_s')} | {f(success,1)} | {f(mean(rr,'worker_p95_ms'))} / {f(mx)} |")
    lines += ['', '## Stress: 0.04 m noise, 0.12 s delay', '', '| Method | Safe | C / T | Arrival mean ± SD (s) | Cylinder mean ± SD; worst (m) | Worst wall (m) | Truth risk mean ± SD | Low speed mean ± SD (s) | SLSQP success (%) | Worker P95 mean / max (ms) |', '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for m in METHODS:
        rr=[r for r in stress if r['method']==m]; cg=min((r['worst_cylinder_gap_m'] for r in rr if finite(r.get('worst_cylinder_gap_m'))),default=None); wg=min((r['worst_wall_gap_m'] for r in rr if finite(r.get('worst_wall_gap_m'))),default=None); mx=max((r['worker_p95_ms'] for r in rr if finite(r.get('worker_p95_ms'))),default=None)
        lines.append(f"| {m} | {ntrue(rr,'safe_arrival')}/{len(rr)} | {ntrue(rr,'collision')} / {ntrue(rr,'timed_out')} | {pm(arrivals(rr),'arrival_s')} | {pm(rr,'worst_cylinder_gap_m')}; {f(cg,3)} | {f(wg,3)} | {pm(rr,'posthoc_risk_integral')} | {pm(rr,'low_speed_s')} | {f(100*mean(rr,'slsqp_success_rate'),1)} | {f(mean(rr,'worker_p95_ms'))} / {f(mx)} |")
    lines += ['', '## Standard per-scenario breakdown', '', 'Each scenario–method cell contains one nominal and four impaired runs.', '', '| Scenario | Method | Safe | C / T | Arrival mean (s) | Worst cylinder / wall (m) | Mean truth risk | Mean worker P95 (ms) |', '|---|---|---:|---:|---:|---:|---:|---:|']
    for scenario in (s for s in SEEDS if any(r['scenario']==s for r in standard)):
      for m in METHODS:
        rr=[r for r in standard if r['method']==m and r['scenario']==scenario]; cg=min((r['worst_cylinder_gap_m'] for r in rr if finite(r.get('worst_cylinder_gap_m'))),default=None); wg=min((r['worst_wall_gap_m'] for r in rr if finite(r.get('worst_wall_gap_m'))),default=None)
        lines.append(f"| {scenario} | {m} | {ntrue(rr,'safe_arrival')}/{len(rr)} | {ntrue(rr,'collision')} / {ntrue(rr,'timed_out')} | {f(mean(arrivals(rr),'arrival_s'))} | {f(cg,3)} / {f(wg,3)} | {f(mean(rr,'posthoc_risk_integral'))} | {f(mean(rr,'worker_p95_ms'))} |")
    lines += ['', '## Paired signed-rank comparisons', '', 'Two-sided Wilcoxon signed-rank tests compare SA-SRM minus each baseline on matching scenario, condition, and seed. Holm–Bonferroni adjustment is applied across the five baseline comparisons separately for each metric and subset; the metric/subset families are not mutually corrected. The table reports the actual number of available pairs: arrival tests include only pairs where both arrived, without imputation. Collision and timeout counts are supplied separately in the CSV. SciPy uses its default zero-difference treatment and method selection. Statistical significance uses adjusted p < 0.05; no causation or scenario-population generality follows from these tests.', '', '| Subset | Metric | Baseline | Matched cells | N pairs | Median SA − baseline | Raw p | Holm p | Significant |', '|---|---|---|---:|---:|---:|---:|---:|---|']
    for r in stats:
        lines.append(f"| {r['subset']} | {r['metric']} | {r['baseline']} | {r['matched_cells']} | {r['n_pairs']} | {f(r['median_diff'],4)} | {f(r['p_raw'],5)} | {f(r['p_holm'],5)} | {'yes' if r['p_holm'] is not None and r['p_holm']<.05 else 'no'} |")
    lines += ['', '## Risk-measure interpretation', '', 'The following are associations in these implementations; the experiment does not isolate the risk formula from all controller and perception choices.', '']
    lines += ['The five baseline implementations use Gaussian VaR, scenario polygons, sample-average CVaR, and two DR-CVaR parameterizations. Occlusion creates natural covariance growth; its outcomes require the eight-second hold-inclusive safety evaluation.']
    lines += ['', '## Exceptional outcomes and diagnostics', '']
    exceptions=[r for r in standard+stress if any(r.get(k) is True for k in ('collision','timed_out','near_miss'))]
    for r in exceptions:
        lines.append(f"- {r['method']} / {r['scenario']} / {r['condition']} / seed {r['scan_seed']}: collision={r['collision']}, near-miss={r['near_miss']}, timeout={r['timed_out']}, outcome={r['outcome']}, cylinder gap {f(r['worst_cylinder_gap_m'],3)} m, wall gap {f(r['worst_wall_gap_m'],3)} m.")
    if not exceptions: lines.append('- None recorded.')
    lines += ['', 'Per-method diagnostics below aggregate standard and stress. RTF is measured from watchdog ticks after the first controller request; P95 is a per-trial solver-worker percentile, not a hard bound on every solve.', '', '| Method | Mean SLSQP success (%) | Mean accepted (%) | Worker P95 mean / max (ms) | Worker max across trials (ms) | RTF range | Retained-plan rejections |', '|---|---:|---:|---:|---:|---:|---:|']
    for m in METHODS:
        rr=[r for r in standard+stress if r['method']==m]; maxp=max((r['worker_p95_ms'] for r in rr if finite(r.get('worker_p95_ms'))),default=None); maxw=max((r['worker_max_ms'] for r in rr if finite(r.get('worker_max_ms'))),default=None); rt=[r['rtf'] for r in rr if finite(r.get('rtf'))]
        lines.append(f"| {m} | {f(100*mean(rr,'slsqp_success_rate'),1)} | {f(100*mean(rr,'accepted_rate'),1)} | {f(mean(rr,'worker_p95_ms'))} / {f(maxp)} | {f(maxw)} | {f(min(rt) if rt else None,3)}–{f(max(rt) if rt else None,3)} | {sum(r.get('retained_plan_recheck_rejected_count') or 0 for r in rr)} |")
    if audit:
        old=next(r for r in standard if r['method']=='Groot2021_S_MPCC' and r['scenario']=='crossing' and r['condition']=='nominal'); a=audit[0]
        lines += ['', '## Groot timing audit', '', f"The CPU-isolated repeat worker P95 was **{f(a['worker_p95_ms'])} ms**, versus **{f(old['worker_p95_ms'])} ms** in the Exp 89 pilot that overlapped analysis/test activity. The corresponding watchdog RTFs were {f(a['rtf'],4)} and {f(old['rtf'],4)}. This single repeat is an audit, not evidence that CPU contention has no effect, and is excluded from the standard and stress trial counts."]
    lines += ['', '## Methodological boundaries', '', '- A small set of fixed scenarios and only one stress seed per scenario limit generalization. The four impaired seeds within a scenario are repeated perturbations, not independent draws of environments; Wilcoxon p-values assume independent paired differences and should be treated as exploratory under this clustering.', '- All methods use the same ROS retained-plan recheck with an SA-SRM uncertainty bubble. Solver guards, slack and retry behavior are not identical to the source publications; this is a comparison of implemented closed-loop systems, not an isolated test of mathematical risk measures.', '- Arrival time conditions on arrival and can be selection-biased; a collision may precede a recorded arrival. Safety counts, collisions and timeouts must accompany timing results. Integrated truth risk grows with exposure duration, making timeout comparisons difficult.', '- The DR ellipse is a moment-relaxed upper bound and the interior is a surrogate. Stress changes noise and delay together, so individual causes and out-of-distribution performance cannot be separated. No confidence intervals on stress rates are claimed from three runs per method.', '- Worker P95 and watchdog RTF describe observed runs, not hard real-time guarantees. Solver success may use a status-zero proxy; consult `slsqp_success_basis` in the trial table. The 85 ms figure is a per-solve online budget and an individual solve can exceed it even when trial P95 does not.', '- Figure 4 overlays obstacle truth from each method; red crosses are approximate sampled collision locations and may not coincide exactly with continuous-time evaluator minima. The original pilot was retained in the matched benchmark; the clean timing audit is independent.', '', 'Figures: [distributions](figures/fig1_multiseed_distributions.png), [Pareto](figures/fig2_pareto_standard.png), [degradation](figures/fig3_degradation_curve.png), [standard trajectories](figures/fig4_trajectories_standard_4scenes.png), [stress trajectories](figures/fig5_trajectories_stress_3scenes.png). Full precision and trial diagnostics are in the accompanying CSV and JSON files.']
    (out/'FINAL_REPORT.md').write_text('\n'.join(lines)+'\n')
