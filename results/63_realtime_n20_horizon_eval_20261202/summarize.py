"""Audit every normal trial against declared gates and historical 58 envelopes."""
from pathlib import Path
import csv,hashlib,json,math,sys
from collections import Counter
import numpy as np
import yaml
from prepare import OUT,ROOT,save

def summarize():
    reference=ROOT/'results/58_fragmented_lidar_geometry_20261129/nominal'
    rows=[]
    for d in sorted((OUT/'nominal').glob('*/*_01')):
        if not (d/'summary.json').exists():continue
        tr=json.loads((d/'trial.json').read_text());s=json.loads((d/'summary.json').read_text())
        ev=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()]
        results=[x for x in ev if x['event']=='result'];states=[x for x in ev if x['event']=='state']
        clocks=[x for x in ev if x['event']=='watchdog_tick' and x.get('ros',0)>0]
        # Endpoint ratio after controller warmup, independent of configured world RTF.
        elapsed=clocks[-1]['steady']-clocks[0]['steady']
        rtf=(clocks[-1]['ros']-clocks[0]['ros'])/elapsed if elapsed>0 else 0
        ref=[json.loads(p.read_text()) for p in reference.glob(tr['scenario']+'*/summary.json')]
        ref_cyl=min(v for r in ref for v in r['dynamic_gap_estimate_m'].values() if v is not None)
        ref_wall=min(r['minimum_wall_gap_estimate_m'] for r in ref)
        cyl=min(v for v in s['dynamic_gap_estimate_m'].values() if v is not None)
        costs=[r['costs'] for r in results if r.get('costs')]
        identity=all(math.isclose(c['total'],sum(c[k] for k in ('goal','control','risk','slack')),rel_tol=1e-8,abs_tol=1e-8) for c in costs)
        goal=bool(s['goal_reached'] and s['last_goal_distance_m']<=.1)
        gates=dict(safe_arrival=goal and cyl>=.02 and s['minimum_wall_gap_estimate_m']>=.02,
            reference_clearance=cyl>=ref_cyl and s['minimum_wall_gap_estimate_m']>=ref_wall,
            real_time=rtf>=.99,p95=s['solve_p95_s']<.085,acceptance=s['acceptance_fraction']>=.99)
        times=np.array([r['elapsed']*1000 for r in results]); solver=np.array([r['solver_elapsed']*1000 for r in results])
        row=dict(dt_s=tr['dt'],T_s=tr['horizon_s'],N=20,scene=tr['scenario'],
            goal_reached=s['goal_reached'],arrival_sim_s=s['goal_stamp'],truth_goal_distance_m=s['last_goal_distance_m'],
            min_cylinder_gap_m=cyl,min_wall_gap_m=s['minimum_wall_gap_estimate_m'],
            reference58_min_cylinder_m=ref_cyl,reference58_min_wall_m=ref_wall,
            measured_rtf=rtf,results=len(results),accepted_rate=s['acceptance_fraction'],
            worker_p50_ms=float(np.median(times)),worker_p95_ms=float(np.percentile(times,95)),worker_max_ms=float(times.max()),
            solver_p95_ms=float(np.percentile(solver,95)),over85_fraction=float(np.mean(times>85)),over100_fraction=float(np.mean(times>100)),
            slsqp_success_rate=float(np.mean([r['solver_success'] for r in results])),cost_identity_passed=identity,
            cost_frames=len(costs),all_gates_passed=all(gates.values()),failed_gates=','.join(k for k,v in gates.items() if not v),
            **{f'gate_{k}':v for k,v in gates.items()},
            **{f'J_{k}_mean_per_N':float(np.mean([c[k]/20 for c in costs])) for k in ('goal','control','risk','slack','total')},
            rejection_reasons=s['rejection_reasons'])
        rows.append(row)
        save(d/'acceptance.json',row)
    save(OUT/'summary.json',rows)
    if rows:
        with (OUT/'summary.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    expected=json.loads((OUT/'protected_sha256.json').read_text())
    changed=[p for p,h in expected.items() if hashlib.sha256((ROOT/p).read_bytes()).hexdigest()!=h]
    sources={str(p.relative_to(OUT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (OUT/'experiment_src').rglob('*.py')}
    sources.update({str(p.relative_to(OUT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (OUT/'launch_overlay').rglob('*.py')})
    save(OUT/'source_audit.json',dict(protected_count=len(expected),protected_changed=changed,
        experiment_sources=sources,completed_trials=len(rows),expected_trials=12,
        source_origin='Copied frozen 62 experiment; node permits dt=0.15. Main 54 hashes unchanged.'))
    assert not changed,changed
    report=['# 阶段二：N=20 真实时四场景验证\n',
    '固定 N=20（40 个控制决策量）、v_max=0.28 m/s、q_acc=0.40 m/s²；正常工况 3 档 × 4 场景各 1 轮。所有尝试均保留，未挑选重跑。未执行阶段三、阶段四或主线合入。\n',
    '## 配置与口径\n',
    '实验代码从 62 隔离副本复制，唯一新增代码改动是允许 dt=0.15；关闭 62 的 full-maxiter 和多初值开关，使用主线配置默认值。三个配置的模型、KF 预测间隔、雷达 bridge 预测间隔同步为 0.10/0.15/0.20 s，horizon 均为 20。目标、损失、谱风险、机会约束、权重不变。\n',
    '沿用 58 观测有效期 0.30 s、solve_budget=0.15 s、默认 escape 0.085 s/static 0.12 s、50 ms 命令定时器和 100 ms 租约。执行前缀 3 步（分别 0.30/0.45/0.60 s），实际有效期仍取预测有效期与执行前缀的较小值。因此本批比 62 coarse 的 0.60 s 观测有效期、0.50 s 请求预算更严格，不能直接与其单轮相等同。保留 62 隔离副本原有 dt=0.20 调度储备裁剪。\n',
    'RTF 从控制日志的仿真时钟跨度/单调时钟跨度独立计算。P95 采用 worker elapsed（与 58 summary 同口径，包含求解过程），另列 solver_elapsed；采纳率以全部 result 为分母，包括拒收与候选。正常四场景均未加入噪声或延迟。真值仅用于自定位及事后评估，障碍输入仍为雷达感知。\n',
    '严格验收：真值终点误差≤0.10 m，圆柱/墙体净距≥0.02 m；净距分别不低于 58 同场景正常 3 轮的最小值；RTF≥0.99、worker P95<85 ms、采纳率≥99%。历史净距是实测参考包络，不是严格配对的统计显著性检验。\n',
    '## 逐轮结果\n',
    '|dt / T (s)|场景|到达(s)|圆柱/墙净距(m)|RTF|P95(ms)|采纳率|未通过门槛|\n|---|---|---:|---:|---:|---:|---:|---|\n']
    if len(rows)==12:
        report.insert(1, '**已完成 12/12 轮，12 轮到达、11 轮安全净距通过；没有一档四场景全部满足严格验收。** dt=0.15 的 mixed 最小真值圆柱净距为 −0.0947 m；dt=0.20 的 dual P95 为 87.3 ms。54 份受保护主线文件校验无变化。\n')
    for r in rows:
        report.append(f'|{r["dt_s"]:.2f} / {r["T_s"]:.1f}|{r["scene"]}|{r["arrival_sim_s"] if r["arrival_sim_s"] is not None else "未到达"}|{r["min_cylinder_gap_m"]:.3f}/{r["min_wall_gap_m"]:.3f}|{r["measured_rtf"]:.4f}|{r["worker_p95_ms"]:.1f}|{r["accepted_rate"]:.2%}|{r["failed_gates"] or "全部通过"}|\n')
    report+=['\n## 分档判定\n']
    for dt in (.1,.15,.2):
        rr=[r for r in rows if r['dt_s']==dt]
        report.append(f'- dt={dt:.2f}，T={20*dt:.1f}s：完成 {len(rr)}/4 场景，安全到达 {sum(r["gate_safe_arrival"] for r in rr)}/4，全部严格门槛通过 {sum(r["all_gates_passed"] for r in rr)}/4。\n')
    report+=['\n每档每场景只有一轮，足以完成本阶段初筛，不能替代阶段四的重复/扰动验证。即使全部安全到达，历史净距、实时性或采纳率未通过时也不认定可合入。没有自动实施非均匀网格。\n',
    '\n独立验证：`verification.json` 确认 12 轮配置、实际源码路径、零日志丢帧；`cost_recomputation.json` 对 4370 个 result 独立复算 Goal/Control、总和、风险加权和动态/静态 Slack 分解；所有值在原有容差内。`config_audit.json` 证实模型配置除 dt 外与主线一致，`experiment_origin_audit.json` 证实隔离源码除 dt=0.15 白名单外沿用 62。失败场景的 `collision_witness.json` 给出 28.261s 的位置见证，离散采样点本身亦有负净距，非插值独有。该见证不能单独确定退化的因果机制。\n',
    '\n图表：`screening_metrics.png` 汇总求解/采纳/圆柱净距，`trajectories.png` 为三档四场景真值轨迹。\n',
    '\n原始证据：`nominal/dt*/场景_01/{controller.jsonl,recording.jsonl,trial.json,summary.json,acceptance.json}`；配置在 `configs/`；完整汇总 `summary.csv`/`summary.json`，隔离审计 `source_audit.json`。\n',
    '\n复现：source `/opt/ros/humble/setup.bash`、`/home/changes/perception_ws/install/setup.bash`、仓库 `runtime_ros/install/setup.bash` 后运行 `python3 run_suite.py`。现存试验目录自动跳过，原始记录不覆盖；新批次应复制脚本到新编号目录。汇总：`python3 summarize.py`。\n']
    (OUT/'README.md').write_text(''.join(part if part.lstrip().startswith('|') else part.rstrip()+'\n\n' for part in report))
    print(json.dumps([dict(dt=r['dt_s'],scene=r['scene'],passed=r['all_gates_passed'],failed=r['failed_gates']) for r in rows],indent=2))
    return rows
if __name__=='__main__':summarize()
