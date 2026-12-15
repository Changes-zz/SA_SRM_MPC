#!/usr/bin/env python3
"""Build publication tables and figures from read-only Gazebo trial records."""
import csv
import json
from pathlib import Path

import numpy as np
from scipy.stats import wilcoxon

from analyze_benchmark import aggregate, extract, numeric
from posthoc_metrics import read_jsonl
from run_benchmark import METHODS, ABLATION_METHODS, SEEDS

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'paper_results/risk_comparison'
SCENES = ('crossing', 'dual', 'mixed')
METRICS = ('arrival_s', 'worst_cylinder_gap_m', 'worst_wall_gap_m',
           'posthoc_risk_integral', 'slsqp_success_rate', 'worker_p95_ms')
CHECKED_LOGS = set()


def load(name):
    rows, _ = extract(ROOT / 'results' / name, name)
    return rows


def validate(rows, expected, label):
    keys = [(r['method'], r['scenario'], r['condition'], r['scan_seed']) for r in rows]
    if len(keys) != len(expected) or set(keys) != expected:
        raise ValueError(f'{label}: duplicate or missing cells; found {len(keys)}, expected {len(expected)}')
    for r in rows:
        d = Path(r['trial_dir'])
        if d not in CHECKED_LOGS:
            for filename in ('controller.jsonl', 'recording.jsonl'):
                entries, errors = read_jsonl(d / filename)
                if errors or not entries:
                    raise ValueError(f'malformed or empty {d / filename}: {errors}')
            CHECKED_LOGS.add(d)
        objects = {}
        for filename in ('summary.json', 'posthoc_metrics.json'):
            obj = json.loads((d / filename).read_text())
            if not isinstance(obj, dict) or not obj:
                raise ValueError(f'malformed {d / filename}')
            objects[filename] = obj
        valid = r.get('validity') or objects['posthoc_metrics.json'].get('validity', {})
        common = (all(valid.get(k) is True for k in ('truth_complete', 'risk_complete',
                                                     'wall_geometry_available')) and
                  valid.get('errors') == [])
        complete = valid.get('trajectory_complete') is True
        edge = (not complete and r.get('outcome') == 'timed_out' and
                r.get('goal_reached') is False and
                objects['posthoc_metrics.json'].get('safe_arrival') is False and
                valid.get('source_stamped_truth') is True and
                valid.get('sufficient_robot_samples') is True and
                valid.get('common_grid_coverage') == 1.0 and
                valid.get('robot_grid_coverage') == 1.0)
        if not (r.get('evaluation_complete') and common and (complete or edge)):
            raise ValueError(f'unsupported trial {d}')
        r['trajectory_complete'] = complete
        r['canonical_truth_supported'] = r.get('truth_supported')
        r['timeout_shutdown_edge'] = edge
        r['truth_supported'] = True
        if edge:
            cg, wg = r['worst_cylinder_gap_m'], r['worst_wall_gap_m']
            if not numeric(cg) or not numeric(wg):
                raise ValueError(f'missing clearance in {d}')
            r['collision'] = min(cg, wg) < 0
            r['near_miss'] = 0 <= min(cg, wg) < .02
            r['safe_arrival'] = False
        for key in METRICS[1:]:
            if not numeric(r.get(key)):
                raise ValueError(f'missing metric {key} in {d}')
        if r.get('goal_reached') and not numeric(r.get('arrival_s')):
            raise ValueError(f'missing arrival time in {d}')
        if r['scenario'] == 'occlusion' and not (d / 'posthoc_hold_metrics.json').is_file():
            raise ValueError(f'missing occlusion hold in {d}')


def write_csv(name, rows):
    if not rows:
        raise ValueError(f'empty table {name}')
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with (OUT / name).open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        writer.writerows(rows)
    (OUT / (Path(name).stem + '.json')).write_text(
        json.dumps(rows, indent=2, allow_nan=False) + '\n')


def paired(rows, regime, alternatives):
    result = []
    for metric in METRICS:
        group = []
        for method in alternatives:
            def key(r):
                return (r['scenario'], r['condition'], r['scan_seed'])
            a = {key(r): r for r in rows if r['method'] == METHODS[0]}
            b = {key(r): r for r in rows if r['method'] == method}
            if a.keys() != b.keys():
                raise ValueError(f'unmatched {regime}: {method}')
            matches = [(a[k], b[k]) for k in sorted(a)]
            pairs = [(x[metric], y[metric]) for x, y in matches
                     if numeric(x.get(metric)) and numeric(y.get(metric)) and
                     (metric != 'arrival_s' or (x['goal_reached'] and y['goal_reached']))]
            diff = np.array([x-y for x, y in pairs])
            p = (1. if np.all(diff == 0) else float(wilcoxon(diff, alternative='two-sided').pvalue)) if len(diff) else None
            group.append(dict(regime=regime, metric=metric, baseline=method,
                              matched_cells=len(matches), n_pairs=len(pairs),
                              median_sa_minus_baseline=float(np.median(diff)) if len(diff) else None,
                              p_raw=p, p_holm=None))
        previous = 0.
        valid = sorted((r for r in group if r['p_raw'] is not None), key=lambda r: r['p_raw'])
        for i, row in enumerate(valid):
            previous = max(previous, min(1., (len(valid)-i) * row['p_raw']))
            row['p_holm'] = previous
        result.extend(group)
    return result


def mean(rows, key):
    vals = [r[key] for r in rows if numeric(r.get(key))]
    return float(np.mean(vals)) if vals else None


def count(rows, key):
    return sum(r.get(key) is True for r in rows)


def arrivals(rows):
    return [r for r in rows if r.get('goal_reached') is True]


def fmt(value, places=2):
    return f'{value:.{places}f}' if numeric(value) else '—'


def summary_row(rows):
    out = aggregate(rows)
    for key in ('worst_wall_gap_m', 'accepted_rate'):
        out['mean_' + key] = mean(rows, key)
    return out


def table_line(rows, method):
    a = summary_row(rows)
    return (f"| {method} | {a['safe_arrivals']}/{len(rows)} | {a['collisions']} / {a['timeouts']} | "
            f"{fmt(a['mean_arrival_s'])} ± {fmt(a['std_arrival_s'])} | "
            f"{fmt(a['worst_worst_cylinder_gap_m'], 3)} | {fmt(a['worst_worst_wall_gap_m'], 3)} | "
            f"{fmt(a['mean_posthoc_risk_integral'])} | {fmt(100*a['mean_slsqp_success_rate'],1)} | "
            f"{fmt(a['mean_worker_p95_ms'])} |")


def build_report(regimes, stats, ablation, abstats, comparisons, edges):
    header = '| Method | Safe | C / T | Arrival mean ± SD (s) | Worst cylinder (m) | Worst wall (m) | Mean truth risk | SLSQP (%) | Worker P95 mean (ms) |'
    sep = '|---|---:|---:|---:|---:|---:|---:|---:|---:|'
    lines = ['# Publication master: risk measures and SA-SRM component ablation', '',
      'The five literature risk-measure baselines and three internal variants are compared against **SA_SRM_MPC**. Standard has 20 trials per method, moderate and stress 12 each; the combined headline has 44 per method (264 total). Moderate and stress each use three scenarios and four matched seeds; ablations use the same 12 moderate cells.', '',
      'Safe arrival requires a confirmed goal and at least 0.02 m cylinder and wall clearance. Collision is a negative gap; a collision may precede arrival or timeout. Arrival time includes only arrivals, including those with collisions. Truth risk is an unnormalized integral over the recorded execution. SLSQP and acceptance are per-trial fractions averaged across trials; worker P95 is a per-trial percentile averaged over trials. Occlusion safety includes its eight-second post-goal hold.', '',
      '## Grand 264-trial combined headline', '', header, sep]
    for m in METHODS:
        lines.append(table_line([r for r in regimes['combined_all_44'] if r['method']==m], m))
    lines += ['', '## Four-level perception degradation: crossing, dual, mixed', '',
              'Nominal: n=3; mild (0.01 m / 0.05 s): n=12; moderate (0.025 m / 0.08 s): n=12; stress (0.04 m / 0.12 s): n=12 per method.', '',
              '| Regime | Method | Safe | C / T | Arrival mean ± SD (s) | Worst cylinder (m) | Worst wall (m) | Mean truth risk | SLSQP (%) | Worker P95 mean (ms) |',
              '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for regime in ('nominal_3scene','mild_3scene','moderate_3scene','stress_3scene'):
        for m in METHODS:
            lines.append('| '+regime+' '+table_line([r for r in regimes[regime] if r['method']==m],m))
    lines += ['', '## Moderate and stress per scenario', '',
              '| Regime / scenario | Method | Safe | C / T | Arrival mean ± SD (s) | Worst cylinder (m) | Worst wall (m) | Mean truth risk | SLSQP (%) | Worker P95 mean (ms) |',
              '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for regime in ('moderate_3scene','stress_3scene'):
        for scenario in SCENES:
            for m in METHODS:
                lines.append('| '+regime+' / '+scenario+' '+table_line([r for r in regimes[regime] if r['method']==m and r['scenario']==scenario],m))
    lines += ['', '## Paired Wilcoxon signed-rank tests and Holm adjustment', '',
              'Two-sided signed-rank tests compare SA-SRM minus baseline on matched scenario, condition and seed. Holm–Bonferroni adjusts the five baseline tests separately within each regime and metric; families across metrics and regimes are not jointly corrected. Arrival pairs require both trials to have arrived; no timeout is imputed. The actual pair count is shown. SciPy uses its default zero handling and method selection, including a normal approximation when ties preclude an exact calculation.', '',
              '| Regime | Metric | Baseline | Matched | Used | Median SA − baseline | Raw p | Holm p |', '|---|---|---|---:|---:|---:|---:|---:|']
    for r in stats:
        lines.append(f"| {r['regime']} | {r['metric']} | {r['baseline']} | {r['matched_cells']} | {r['n_pairs']} | {fmt(r['median_sa_minus_baseline'],4)} | {fmt(r['p_raw'],5)} | {fmt(r['p_holm'],5)} |")
    lines += ['', '## Internal SA-SRM component ablation, moderate (n=12)', '', header, sep]
    for m in (METHODS[0],)+ABLATION_METHODS:
        lines.append(table_line([r for r in ablation if r['method']==m],m))
    lines += ['', 'Fixed-low uses θ=0, fixed-high θ=5, and NoClosing sets κ=0. Paired two-sided Wilcoxon tests compare SA-SRM with each variant; Holm is applied across three variants per metric.', '',
              '| Metric | Variant | Matched | Used | Median SA − variant | Raw p | Holm p |', '|---|---|---:|---:|---:|---:|---:|']
    for r in abstats:
        lines.append(f"| {r['metric']} | {r['baseline']} | {r['matched_cells']} | {r['n_pairs']} | {fmt(r['median_sa_minus_baseline'],4)} | {fmt(r['p_raw'],5)} | {fmt(r['p_holm'],5)} |")
    lines += ['', '## Solver vulnerability and before/after verification', '',
              'The whole-horizon reserve could be unreachable while braking placed the robot in the path of an oncoming obstacle. The fix admits a guarded active escape when braking violates the minimum gap and the escape improves clearance; the separate infeasible-seed fix retains a guarded budget iterate. The following pairs compare the 12 moderate SA-SRM runs before and after the solver fix.', '',
              '| Scenario / seed | Safe before → after | Cylinder gap before → after (m) | SLSQP before → after (%) |', '|---|---:|---:|---:|']
    for r in comparisons:
        lines.append(f"| {r['scenario']} / {r['scan_seed']} | {r['safe_arrival_before']} → {r['safe_arrival_after']} | {fmt(r['worst_cylinder_gap_m_before'],3)} → {fmt(r['worst_cylinder_gap_m_after'],3)} | {fmt(100*r['slsqp_success_rate_before'],1)} → {fmt(100*r['slsqp_success_rate_after'],1)} |")
    b=sum(r['safe_arrival_before'] is True for r in comparisons); a=sum(r['safe_arrival_after'] is True for r in comparisons)
    lines += ['', f'Safe arrivals: **{b}/12 → {a}/12**. The independent solver regression tests exercise both fixes. The retained-plan `recheck_remaining_plan` was decoupled from the baseline risk measure; the moderate baseline, fixed SA-SRM, stress, and ablation runs use the unified fixed and decoupled codebase. This is a code provenance statement, not a randomized isolation of recheck effects.', '',
              '## Truth support and timeout shutdown edges', '',
              'All 324 table entries (264 main + 48 ablation + 12 pre-fix; the 12 full moderate trials appear in both the main and ablation tables) satisfy the requested master support policy. All arrived trials retain the canonical complete-trajectory requirement. For timed-out trials only, the master accepts incomplete trajectory flags when source-stamped truth, sufficient robot samples, complete truth and risk, wall geometry, both grid coverages of 1.0, and an empty error list are present. The recorded interval remains shorter than the requested timeout; this does not establish safety in the unrecorded tail. These four records (4/324 entries) use that exception:', '']
    for r in edges:
        lines.append(f"- `{r['source']}/{r['attempt']}`: outcome timed_out; canonical trajectory_complete=false; master timeout exception=true.")
    lines += ['', 'The trial CSV retains `trajectory_complete`, `canonical_truth_supported`, and `timeout_shutdown_edge`; for these timeouts, collision and near-miss reflect only the recorded supported interval, and safe arrival remains false.', '',
              '## Methodological boundaries', '',
              '- Standard 89/90/91 preceded the solver and recheck fixes; moderate, stress, and ablation used the unified fixed and decoupled codebase. Comparisons across these regimes therefore also cross code revisions.',
              '- At 0.04 m scan noise, LiDAR static-cluster fragmentation affects all six controllers. Noise and delay change together, so their separate effects are not identified.',
              '- Repeated seeds within a scenario are clustered; paired Wilcoxon tests are exploratory and do not establish generalization across scenarios. Conditional arrival times are subject to selection and exclude timeouts. The parametrized `test_recheck_uses_method_specific_directional_margin` verifies each baseline recheck margin and verifies that changing the SA-SRM delta does not alter a baseline margin.',
              '- SLSQP convergence and worker P95 summarize observed trials and do not establish hard real-time guarantees. Trial risk integrals are duration-dependent. In the stress outcome chart, “arrived, unsafe” includes one near-miss arrival without a collision; timeout counts can also contain a collision.',
              '- The mechanistic plot shows the maximum predicted covariance uncertainty and corresponding maximum logged θ across obstacle/horizon cells. Clearance is interpolated cylinder truth on recorded odometry samples; the 0.65 m line is the configured risk distance, not a collision boundary.', '',
              'Full-precision trial, summary and paired-statistic CSV/JSON tables and the five figures accompany this report.']
    (OUT/'PAPER_MASTER_REPORT.md').write_text('\n'.join(lines)+'\n')


def figures(regimes, ablation):
    import sys
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from collections import defaultdict
    sys.path.insert(0, str(ROOT))
    sys.path.insert(0, str(ROOT/'sa_srm_mpc_ros'))
    from sa_srm_mpc_ros.srm_shadow import align_prediction
    from integration.settings import load_config
    from risk.adaptive_theta import compute_prediction_uncertainty, adaptive_theta
    colors = ['#0072B2','#E69F00','#009E73','#CC79A7','#D55E00','#56B4E9']
    labels = ['SA-SRM','Gaussian VaR','Scenario','SAA-CVaR','DR-CVaR .95','DR-CVaR .80']
    plt.rcParams.update({'font.size':9, 'axes.spines.top':False, 'axes.spines.right':False,
                         'figure.facecolor':'white', 'savefig.facecolor':'white', 'axes.grid':True,
                         'grid.alpha':.18, 'axes.axisbelow':True})
    dest=OUT/'figures'; dest.mkdir(exist_ok=True)
    legend=[Line2D([0],[0],color=c,marker='o',label=l) for c,l in zip(colors,labels)]
    def save(fig, name):
        fig.savefig(dest/name,dpi=220,facecolor='white'); plt.close(fig)
    names=['nominal_3scene','mild_3scene','moderate_3scene','stress_3scene']
    xt=['Nominal\nn=3','Mild\n0.01 m / 0.05 s\nn=12','Moderate\n0.025 m / 0.08 s\nn=12','Stress\n0.04 m / 0.12 s\nn=12']
    fig, axes=plt.subplots(2,2,figsize=(13.5,8.8)); fig.subplots_adjust(left=.08,right=.98,bottom=.09,top=.83,wspace=.27,hspace=.46)
    fig.legend(handles=legend,loc='upper center',bbox_to_anchor=(.5,.98),ncol=3,frameon=False)
    for m,c in zip(METHODS,colors):
        groups=[[r for r in regimes[name] if r['method']==m] for name in names]
        series=[[100*count(g,'safe_arrival')/len(g) for g in groups], [mean(arrivals(g),'arrival_s') for g in groups],
                [100*mean(g,'slsqp_success_rate') for g in groups], [mean(g,'worker_p95_ms') for g in groups]]
        for ax,y in zip(axes.flat,series): ax.plot(range(4),y,marker='o',color=c,lw=1.6,ms=4)
    for ax,title,ylabel in zip(axes.flat,['(a) Safe arrival','(b) Arrival time','(c) SLSQP convergence','(d) Compute'],['Safe arrival (%)','Mean arrival among arrivals (s)','Mean convergence (%)','Mean worker P95 (ms)']):
        ax.set(title=title,ylabel=ylabel); ax.set_xticks(range(4),xt,fontsize=8); ax.set_xlim(-.2,3.2)
    axes[1,1].axhline(85,color='#666666',ls='--',lw=1); axes[1,1].text(.98,85,'85 ms',transform=axes[1,1].get_yaxis_transform(),ha='right',va='bottom',fontsize=8)
    save(fig,'fig_master_1_degradation_4level.png')
    rng=np.random.default_rng(89194)
    def box(ax,groups,show_tc=False):
        for i,(g,c) in enumerate(zip(groups,colors)):
            y=[r['arrival_s'] for r in arrivals(g) if numeric(r.get('arrival_s'))]
            if y:
                ax.boxplot([y],positions=[i],widths=.5,showfliers=False,patch_artist=True,boxprops={'facecolor':c,'alpha':.35,'edgecolor':c},medianprops={'color':c})
                ax.scatter(i+rng.uniform(-.15,.15,len(y)),y,s=12,color=c,alpha=.75,zorder=3)
            label=f"T:{count(g,'timed_out')} C:{count(g,'collision')}" if show_tc else f'n={len(y)}'
            ax.text(i,1.015,label,transform=ax.get_xaxis_transform(),ha='center',va='bottom',fontsize=7)
        ax.set_xticks(range(6),labels,rotation=35,ha='right',fontsize=8); ax.set_ylabel('Arrival among arrivals (s)')
    moderate=[[r for r in regimes['moderate_3scene'] if r['method']==m] for m in METHODS]
    fig,ax=plt.subplots(1,3,figsize=(15.5,5.2)); fig.subplots_adjust(left=.055,right=.82,bottom=.24,top=.82,wspace=.48)
    ax[0].set_title('(a) Arrival times',pad=20); box(ax[0],moderate,True)
    x=np.arange(6); cylinder=[min(r['worst_cylinder_gap_m'] for r in g) for g in moderate]; wall=[min(r['worst_wall_gap_m'] for r in g) for g in moderate]
    ax[1].bar(x-.18,cylinder,.36,color='#0072B2',label='Worst cylinder'); ax[1].bar(x+.18,wall,.36,color='#E69F00',label='Worst wall'); ax[1].axhline(.02,color='.3',ls='--',lw=1)
    for i in (0, 4, 5):
        ax[1].annotate(f'{wall[i]:.3f}',(x[i]+.18,wall[i]),xytext=(0,4),textcoords='offset points',ha='center',fontsize=7)
    ax[1].annotate(f'{cylinder[0]:.3f}',(x[0]-.18,cylinder[0]),xytext=(0,4),textcoords='offset points',ha='center',fontsize=7)
    ax[1].set_title('(b) Minimum surface gaps'); ax[1].set_ylabel('Worst gap (m)'); ax[1].set_xticks(x,labels,rotation=35,ha='right',fontsize=8); ax[1].legend(loc='upper center',bbox_to_anchor=(.5,1.20),ncol=2,frameon=False,fontsize=8)
    for i,(g,c) in enumerate(zip(moderate,colors)):
        xv=mean(arrivals(g),'arrival_s'); yv=mean(g,'worker_p95_ms'); ax[2].scatter(xv,yv,color=c,s=38)
        ax[2].annotate(f'{labels[i]}  {count(g,"safe_arrival")}/12  {cylinder[i]:.3f} m',(xv,yv),xytext=(1.05,.92-i*.14),textcoords='axes fraction',ha='left',va='center',fontsize=7,color=c,arrowprops={'arrowstyle':'-','color':c,'lw':.6},clip_on=False)
    ax[2].set(title='(c) Efficiency / compute',xlabel='Mean arrival among arrivals (s)',ylabel='Mean worker P95 (ms)')
    save(fig,'fig_master_2_moderate_72.png')
    stress=[[r for r in regimes['stress_3scene'] if r['method']==m] for m in METHODS]
    fig,ax=plt.subplots(1,3,figsize=(15.5,5.2)); fig.subplots_adjust(left=.06,right=.98,bottom=.24,top=.79,wspace=.42)
    outcomes=np.array([[count(g,'safe_arrival'),sum(r['goal_reached'] and not r['safe_arrival'] for r in g),count(g,'timed_out')] for g in stress]); bottom=np.zeros(6)
    for j,(label,c) in enumerate([('Safe arrival','#009E73'),('Arrived, unsafe','#E69F00'),('Timed out','#999999')]):
        ax[0].bar(x,outcomes[:,j],bottom=bottom,color=c,label=label)
        for i,val in enumerate(outcomes[:,j]):
            if val: ax[0].text(i,bottom[i]+val/2,str(val),ha='center',va='center',fontsize=8)
        bottom+=outcomes[:,j]
    ax[0].set(title='(a) Outcomes',ylabel='Trials'); ax[0].set_xticks(x,labels,rotation=35,ha='right',fontsize=8); ax[0].legend(loc='upper center',bbox_to_anchor=(.5,1.24),ncol=2,frameon=False,fontsize=7)
    ax[1].set_title('(b) Arrival times',pad=18); box(ax[1],stress)
    ax[2].bar(x-.18,[100*mean(g,'slsqp_success_rate') for g in stress],.36,color='#0072B2',label='SLSQP'); ax[2].bar(x+.18,[100*mean(g,'accepted_rate') for g in stress],.36,color='#E69F00',label='Accepted'); ax[2].set(title='(c) Solver and plan rates',ylabel='Mean rate (%)'); ax[2].set_xticks(x,labels,rotation=35,ha='right',fontsize=8); ax[2].legend(loc='upper center',bbox_to_anchor=(.5,1.19),ncol=2,frameon=False,fontsize=8)
    save(fig,'fig_master_3_stress_72.png')
    am=(METHODS[0],)+ABLATION_METHODS; al=['Full','θ=0','θ=5','κ=0']; ag=[[r for r in ablation if r['method']==m] for m in am]; xx=np.arange(4)
    fig,ax=plt.subplots(1,3,figsize=(15,5)); fig.subplots_adjust(left=.06,right=.94,bottom=.17,top=.82,wspace=.42)
    means=[mean(arrivals(g),'arrival_s') for g in ag]; sd=[np.std([r['arrival_s'] for r in arrivals(g)],ddof=1) for g in ag]
    ax[0].bar(xx,means,yerr=sd,color=colors[:4],capsize=3); ax[0].set_ylim(0,max(a+b for a,b in zip(means,sd))*1.23)
    for i,g in enumerate(ag): ax[0].text(i,means[i]+sd[i]+1,f"{count(g,'safe_arrival')}/12",ha='center',fontsize=8)
    ax[0].set(title='(a) Arrival mean ± SD',ylabel='Arrival (s)'); ax[0].set_xticks(xx,al)
    for shift,key,col,lab,fn in [(-.25,'worst_cylinder_gap_m','#0072B2','Mean cylinder',np.mean),(0,'worst_cylinder_gap_m','#E69F00','Worst cylinder',min),(.25,'worst_wall_gap_m','#009E73','Worst wall',min)]: ax[1].bar(xx+shift,[fn([r[key] for r in g]) for g in ag],.25,color=col,label=lab)
    ax[1].axhline(0,color='.3',ls='--',lw=1); ax[1].set(title='(b) Surface gaps',ylabel='Gap (m)'); ax[1].set_xticks(xx,al); ax[1].legend(loc='upper center',bbox_to_anchor=(.5,1.25),ncol=2,frameon=False,fontsize=7)
    a2=ax[2].twinx(); ax[2].bar(xx-.18,[mean(g,'posthoc_risk_integral') for g in ag],.36,color='#0072B2',label='Truth risk'); a2.bar(xx+.18,[mean(g,'worker_p95_ms') for g in ag],.36,color='#E69F00',label='Worker P95'); ax[2].set(title='(c) Risk and compute',ylabel='Mean truth risk integral'); a2.set_ylabel('Mean worker P95 (ms)'); ax[2].set_xticks(xx,al); ax[2].legend(handles=[plt.Rectangle((0,0),1,1,color='#0072B2',label='Truth risk'),plt.Rectangle((0,0),1,1,color='#E69F00',label='Worker P95')],loc='upper center',bbox_to_anchor=(.5,1.2),ncol=2,frameon=False,fontsize=8)
    save(fig,'fig_master_4_internal_ablation.png')
    trial=ROOT/'results/92_moderate_sa_srm_fixed/trials/SA_SRM_MPC_dual_moderate_6501'; metrics=json.loads((trial/'posthoc_metrics.json').read_text()); trace,errors=read_jsonl(trial/'controller.jsonl'); recording,errors2=read_jsonl(trial/'recording.jsonl')
    if errors or errors2: raise ValueError('invalid mechanistic trace')
    config=load_config(ROOT/'benchmarks/risk_measures/mpc_roots/SA_SRM_MPC/integration_config.yaml'); requests={r['plan_id']:r for r in trace if r.get('event')=='request'}
    times=[]; sigmas=[]; thetas=[]
    for result in trace:
        if result.get('event')!='result' or not result.get('theta') or result.get('plan_id') not in requests: continue
        req=requests[result['plan_id']]; covs=[]
        for o in req['obstacles']:
            try: covs.append(align_prediction(o,req['state_stamp'],config,expected_acceleration_std=o['acceleration_std'])['cov_states'][:,:2,:2])
            except ValueError: continue
        if not covs: continue
        sigma=float(np.max(compute_prediction_uncertainty(np.array(covs)))); theta=float(np.max(result['theta']))
        expected_theta = float(adaptive_theta(sigma, **{k:config['risk'][k] for k in ('theta_min','theta_max','sigma_ref')}))
        if not np.isclose(theta, expected_theta, rtol=1e-8, atol=1e-8):
            raise ValueError(f"logged theta disagrees with reconstructed covariance for plan {result['plan_id']}")
        times.append(req['state_stamp']-metrics['first_request_ros']); sigmas.append(sigma); thetas.append(theta)
    if not times: raise ValueError('no supported uncertainty trace')
    od=[r for r in recording if r.get('type')=='odom' and metrics['first_request_ros']<=r['stamp']<=metrics['goal_stamp_ros']]; truth=defaultdict(list)
    for r in recording:
        if r.get('type')=='truth' and r.get('frame')=='world': truth[r['id']].append(r)
    t=np.array([r['stamp'] for r in od]); xy=np.array([r['position'] for r in od]); speed=np.array([np.linalg.norm(r['velocity']) for r in od]); curves=[]
    for seq in truth.values():
        seq.sort(key=lambda r:r['stamp']); ts=np.array([r['stamp'] for r in seq]); pts=np.array([r['position'] for r in seq]); mask=(t>=ts[0])&(t<=ts[-1]); p=np.column_stack([np.interp(t,ts,pts[:,j]) for j in (0,1)]); gap=np.linalg.norm(xy-p,axis=1)-.5; gap[~mask]=np.nan; curves.append(gap)
    if not curves: raise ValueError('missing truth trace')
    gap=np.nanmin(np.array(curves),axis=0); fig,ax=plt.subplots(3,1,figsize=(11.5,7.5),sharex=True); fig.subplots_adjust(left=.10,right=.90,bottom=.10,top=.95,hspace=.37)
    ax[0].plot(times,sigmas,color='#0072B2',lw=1); ax[0].set(title='(a) Maximum predicted position uncertainty',ylabel='σ max (m)')
    ax[1].plot(times,thetas,color='#CC79A7',lw=1); ax[1].set(title='(b) Maximum logged adaptive θ',ylabel='θ')
    ax[2].plot(t-metrics['first_request_ros'],speed,color='#0072B2',label='Robot speed'); ax[2].set(title='(c) Speed and true cylinder clearance',ylabel='Speed (m/s)',xlabel='Time since first request (s)'); axr=ax[2].twinx(); axr.plot(t-metrics['first_request_ros'],gap,color='#D55E00',label='True cylinder gap'); axr.axhline(.65,color='#666666',ls='--',lw=1,label='d_safe = 0.65 m'); axr.set_ylabel('Cylinder surface gap (m)'); ax[2].legend(handles=[Line2D([0],[0],color='#0072B2',label='Speed'),Line2D([0],[0],color='#D55E00',label='Cylinder gap'),Line2D([0],[0],color='#666666',ls='--',label='d_safe = 0.65 m')],loc='upper center',bbox_to_anchor=(.5,-.45),ncol=3,frameon=False,fontsize=8)
    fig.subplots_adjust(bottom=.17)
    save(fig,'fig_master_5_theta_adaptation.png')


def main():
    original = json.loads((ROOT / 'results/89_risk_measure_comparison/trial_metrics.json').read_text())
    for row in original:
        row['scan_seed'] = 1 if row['condition'] == 'nominal' else SEEDS[row['scenario']]
        row['source'] = '89_risk_measure_comparison'
        row['trial_dir'] = str(ROOT / 'results/89_risk_measure_comparison/trials' / row['attempt'])
    exp90 = load('90_multiseed_and_stress_comparison')
    occlusion = load('91_occlusion_risk_comparison')
    old = load('92_moderate_degradation_72')
    fixed = load('92_moderate_sa_srm_fixed')
    stress = load('93_stress_multiseed_72')
    variants = load('94_sa_srm_ablation_moderate_36')
    standard = original + [r for r in exp90 if r['condition'] == 'impaired'] + occlusion
    pre = [r for r in old if r['method'] == METHODS[0]]
    moderate = [r for r in old if r['method'] != METHODS[0]] + fixed
    ablation = fixed + variants
    standard_cells = {(m, s, c, seed) for m in METHODS for s, first in SEEDS.items()
                      for c, seed in [('nominal', 1)] + [('impaired', first+i) for i in range(4)]}
    def cells(methods, condition, offset):
        return {(m, s, condition, SEEDS[s] + offset + i)
                for m in methods for s in SCENES for i in range(4)}
    validate(standard, standard_cells, 'standard')
    validate(moderate, cells(METHODS, 'moderate', 2000), 'moderate')
    validate(stress, cells(METHODS, 'stress', 1000), 'stress')
    validate(ablation, cells((METHODS[0],) + ABLATION_METHODS, 'moderate', 2000), 'ablation')
    validate(pre, cells((METHODS[0],), 'moderate', 2000), 'pre-fix')
    edges = [r for r in standard + moderate + stress + ablation + pre if r['timeout_shutdown_edge']]
    expected_edges = {'Hakobyan2023_DR_MPC_dual_moderate_6503',
                      'Hakobyan2023_DR_MPC_dual_moderate_6504',
                      'Hakobyan2023_DR_MPC_crossing_stress_5402',
                      'Zhu2019_CC_MPC_dual_stress_5503'}
    if len(edges) != 4 or {r['attempt'] for r in edges} != expected_edges:
        raise ValueError('Unexpected timeout exception set; review the evidence')
    regimes = {
        'nominal_3scene': [r for r in standard if r['scenario'] in SCENES and r['condition'] == 'nominal'],
        'mild_3scene': [r for r in standard if r['scenario'] in SCENES and r['condition'] == 'impaired'],
        'standard_4scene': standard, 'moderate_3scene': moderate, 'stress_3scene': stress,
        'degraded_mod_stress_24': moderate + stress, 'combined_all_44': standard + moderate + stress,
    }
    OUT.mkdir(parents=True, exist_ok=True)
    write_csv('master_all_trials.csv', standard + moderate + stress)
    summary = [dict(regime=regime, method=m, **summary_row([r for r in rows if r['method'] == m]))
               for regime, rows in regimes.items() for m in METHODS]
    write_csv('master_summary_by_regime.csv', summary)
    stats = []
    for regime in ('standard_4scene', 'moderate_3scene', 'stress_3scene', 'degraded_mod_stress_24'):
        stats += paired(regimes[regime], regime, METHODS[1:])
    write_csv('master_paired_stats_vs_sa_srm.csv', stats)
    write_csv('ablation_moderate_trials.csv', ablation)
    ab_summary = [dict(method=m, **summary_row([r for r in ablation if r['method'] == m]))
                  for m in (METHODS[0],) + ABLATION_METHODS]
    write_csv('ablation_moderate_summary.csv', ab_summary)
    abstats = paired(ablation, 'ablation_moderate', ABLATION_METHODS)
    write_csv('ablation_moderate_paired_stats.csv', abstats)
    before = {(r['scenario'], r['scan_seed']): r for r in pre}
    after = {(r['scenario'], r['scan_seed']): r for r in fixed}
    comparisons = []
    for key in sorted(before):
        a, b = before[key], after[key]
        row = dict(scenario=key[0], scan_seed=key[1])
        for metric in ('safe_arrival', 'collision', 'goal_reached') + METRICS:
            row[metric + '_before'] = a.get(metric)
            row[metric + '_after'] = b.get(metric)
        comparisons.append(row)
    write_csv('solver_fix_before_after.csv', comparisons)
    figures(regimes, ablation)
    build_report(regimes, stats, ablation, abstats, comparisons, edges)
    print('Validated standard 120/120, moderate 72/72, stress 72/72, ablation 48/48 and pre-fix 12/12 under the master support policy; four timeout shutdown exceptions.')


if __name__ == '__main__':
    main()
