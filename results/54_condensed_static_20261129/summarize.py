"""Rebuild tables from unchanged per-trial evaluations and raw controller traces."""
from pathlib import Path
import collections
import hashlib
import json

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[1]


def collect(group):
    rows = []
    for path in sorted((ROOT/group).glob('*/summary.json')):
        summary = json.loads(path.read_text())
        requests = []
        fallbacks = collections.Counter()
        for line in (path.parent/'controller.jsonl').open():
            r = json.loads(line)
            if r.get('event') == 'request': requests.append(r['ros'])
            if r.get('event') == 'result': fallbacks[r.get('fallback_reason') or 'converged'] += 1
        gaps = [v for v in summary['dynamic_gap_estimate_m'].values() if v is not None]
        wall = summary['minimum_wall_gap_estimate_m']
        rows.append(dict(group=group, trial=path.parent.name, scene=summary['scenario'],
            passed=bool(summary['goal_reached'] and gaps and min(gaps) >= .02 and wall is not None and wall >= .02),
            goal_reached=summary['goal_reached'], dynamic_gap=min(gaps) if gaps else None, wall_gap=wall,
            dynamic_gaps=summary['dynamic_gap_estimate_m'], acceptance=summary['acceptance_fraction'],
            solve_p95=summary['solve_p95_s'],
            arrival_s=summary['goal_stamp']-min(requests) if summary['goal_stamp'] is not None and requests else None,
            fallbacks=dict(fallbacks), rejections=summary['rejection_reasons']))
    return rows


def render():
    rows = [r for g in ('pilot', 'geometry_fix', 'nominal', 'impaired') for r in collect(g)]
    final = [r for r in rows if r['group'] in ('nominal', 'impaired')]
    (ROOT/'comparison.json').write_text(json.dumps(rows, indent=2, ensure_ascii=False)+'\n')
    lines = ['# 全量静态圆解析消元与 KS 聚合验证（2026-11-29）', '',
        f"当前已完成最终批次 {len(final)} 轮，安全到达 {sum(r['passed'] for r in final)} 轮。"
        '门槛沿用现有评估器：到达目标、动态与墙体最小模型净距均 ≥0.02 m。', '',
        '## 实现与数学边界', '',
        '- 在线雷达模式使用全部输入静态圆，不做 Top-K，也不进行可达距离裁剪。'
        '非雷达模式保留显式松弛参考实现，用于既有离线公式回归。',
        '- 将每个静态松弛精确代入 `s*=max(0, robot_radius+radius+d_min+knot_margin-distance)`；'
        '原平方松弛代价及其解析梯度完整保留。动态预测、Monte Carlo 样本、自适应 θ、SRM、动态机会约束公式未改。',
        '- 有限静态松弛上界转为对应距离下界；与原执行段不恶化条件、全时域 hard_gap 一起，'
        '用**未除以 M**的稳定 LogSumExp 聚合成每步一条约束。β=max(100, ln(M)/0.001)，'
        '因此聚合值始终不大于真实最小间隙，额外保守量最多 1 mm。'
        '松弛消元精确等价；聚合约束略微收紧可行域，并非整个 NLP 严格等价。',
        '- 静态优化变量从 M×N 降为 0，静态约束从 M×N 降为 N。全部静态圆逐次参与代价与约束计算。'
        '此处“全部”指传给求解器的场景；上游原有 ROI/容量策略仍在，其遗漏会标记可见性不完整。',
        '- 保留全量 `static_segment_clearance` / `static_escape_violation` 的连续线段检查、'
        '输入和速度检查、动态余量检查。求解前预置的候选也必须完整通过这些检查；'
        '预算接管仍报告 status=9、solver_success=false，不伪装为收敛。',
        '- `config.yaml` / `integration_config.yaml` 与 Stage 1、预测和风险源码保持不变，'
        '场景速度仍为当前 0.28 m/s，控制前进约束保持不变。', '',
        '## 验证中定位并修复的问题', '',
        '只改求解器的 `pilot/dual_01` 虽到达，r3_b 净距仍为负。原始雷达在移动圆柱表面拟合出约 0.15–0.20 m 短弦，'
        '桥接器却用配置 spacing=1 m 统一生成半径 0.5 m 静态圆。原始记录和失败结果完整保留。', '',
        '修复两处：只有被本帧活跃、速度≥0.12 m/s 动态轨迹完整包含的短线段/原始圆拟合才可去重；'
        '保留长墙、仅相交几何、独立静态轨迹、暂失/暂定/陈旧轨迹附近几何。'
        '离散圆半径改用实际相邻采样间距的一半，仍完整覆盖整条观测线段，避免把短弦夸大为大静态柱。'
        '原始 world_raw 发布不改，过滤没有读取 Gazebo 真值。', '',
        '| 阶段 | 到达 | r3_b 最小净距/m | 墙体最小净距/m | 接受率 | 求解P95/ms |',
        '|---|---:|---:|---:|---:|---:|']
    for r in rows:
        if r['group'] in ('pilot','geometry_fix'):
            lines.append(f"| {r['group']} | {r['goal_reached']} | {r['dynamic_gaps'].get('r3_b',0):.3f} | {r['wall_gap']:.3f} | {r['acceptance']:.1%} | {1000*r['solve_p95']:.1f} |")
    lines += ['', '![轨迹、QP 耗时与最小净距对比](validation_overview.png)', '', '## 四场景最终重复验证', '',
        '每轮新建隔离世界，使用项目现有 `run_wall_dynamic_suite.py`、`run_wall_smoke.py` 和 `evaluate_wall_dynamic.py`。'
        '正常每场景 3 轮；加噪每场景 1 轮（扫描噪声 0.01 m、延迟 0.05 s）。'
        '真值只供录制后独立评估使用。到达用时从首个求解请求计时，P95 列取各轮 P95 最大值。', '',
        '| 批次 | 场景 | 安全到达 | 最小圆柱净距/m | 最小墙距/m | 最大P95/ms | 最低接受率 | 到达用时/s |',
        '|---|---|---:|---:|---:|---:|---:|---:|']
    for group in ('nominal','impaired'):
        for scene in ('crossing','dual','mixed','occlusion'):
            rr = [r for r in final if r['group']==group and r['scene']==scene]
            if not rr: continue
            times = [r['arrival_s'] for r in rr if r['arrival_s'] is not None]
            arrival = f'{min(times):.2f}–{max(times):.2f}' if times else '未到达'
            lines.append(f"| {group} | {scene} | {sum(r['passed'] for r in rr)}/{len(rr)} | {min(r['dynamic_gap'] for r in rr):.3f} | {min(r['wall_gap'] for r in rr):.3f} | {max(r['solve_p95'] for r in rr)*1000:.1f} | {min(r['acceptance'] for r in rr):.1%} | {arrival} |")
    lines += ['', '## 剩余问题', '',
        '本批次负间隙已消除，但绕行和所有求解失败尚未完全消除。正常 dual 到达用时为 47.29–69.53 s。'
        '加噪 dual 接受率为 93.3%，有 21 次预算耗尽且无可用安全候选、7 次 SLSQP 报告约束不相容、'
        '3 次预测过期拒收；这些记录全部保留。预算耗尽标签不能单独证明剩余原因仍是静态维数。'
        '本轮保持现有目标函数和运动学，没有追加后绕/近终点策略来掩盖这些剩余现象。', '',
        '## 接管与拒收明细', '',
        '接受率是控制器接收率，不能当作 SLSQP 收敛率；以下单独保留所有预算与逃逸候选计数。', '',
        '| 批次/轮次 | 正常收敛结果 | 预算候选 | 逃逸候选 | 其他回退 | 控制器拒收 |',
        '|---|---:|---:|---:|---|---|']
    for r in final:
        counts = r['fallbacks']
        other = {k:v for k,v in counts.items() if k not in ('converged','budget_candidate','escape_candidate')}
        lines.append(f"| {r['group']}/{r['trial']} | {counts.get('converged',0)} | {counts.get('budget_candidate',0)} | {counts.get('escape_candidate',0)} | {other or '无'} | {r['rejections'] or '无'} |")
    bench = json.loads((ROOT/'benchmark.json').read_text())
    lines += ['', '## 维数与耗时基准', '',
        '固定 N=20、无动态障碍；包含 NumPy 解析求值和最多 5 次 SLSQP 迭代，计时为本机实测，'
        '不是实时上界或两种求解轨迹完全一致的声明。100 圆显式 QP 未运行。', '',
        '| 静态圆 | 形式 | 总变量 | 静态约束 | 求值中位数/ms | SLSQP每迭代/ms |',
        '|---:|---|---:|---:|---:|---:|']
    for b in bench:
        lines.append(f"| {b['circles']} | {b['formulation']} | {b['decision_variables']} | {b['static_constraints']} | {b['evaluation_median_ms']:.3f} | {b['slsqp_ms_per_iteration']:.3f} |")
    lines += ['', '## 回归、证据与复现', '',
        '- `pytest_complete.log`：512 项全部通过；覆盖显式消元代价等价、解析梯度、KS 下界和误差界、0/1/4/20/100 圆维数、'
        '第四个障碍物阻挡、100 圆窄通道完整求解、首次回调前超时、全量安全检查、短弦回归和线段覆盖。',
        '- `pytest_with_simulation.log` 保留一次并发测试的环境失败：测试固定绑定的 DDS 230 域端口正被本轮仿真占用。仿真退出后完整重跑，未修改测试或绕过检查。',
        '- `offline.json`：8 个 Stage 1 用例和 2 个集成用例全部到达；`protected_sources.json` 验证 20 个配置/算法文件未改。',
        '- 最终批次与几何修复轮共 17 轮的源码清单均与当前运行源码一致，见 `final_source_verification.json`。',
        '- `before/`、`after/`、SHA256 清单保存本轮修改前后源码；各 trial 保存配置、源码清单、'
        'controller.jsonl、recording.jsonl、summary.json。`comparison.json` 保存完整数值。',
        '- 重建本报告：`python3 results/54_condensed_static_20261129/summarize.py`。'
        '耗时基准：`OPENBLAS_NUM_THREADS=1 python3 tools/benchmark_condensed_static.py --output /tmp/condensed_benchmark.json`。',
        '- 重新运行仿真须使用新输出目录：加载 ROS/感知/本仓库 overlay 后，'
        '`python3 sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py --output /tmp/new_condensed_suite --repetitions 3 --continue-after-failure`。'
        '加 `--impaired` 验证噪声与延迟；用空闲的 `--domain` / `--port`。', '',
        '这些结果是有限仿真样本，不是任意地图或感知误差下的安全证明。'
        '模型净距采用圆形车体和采样里程计/障碍轨迹插值，没有接触传感器或定位误差上界。'
        '本轮未扩展全局规划、额外绕行策略或新的终点初始化，也未执行实车实验。', '']
    # Verify the protected inputs independently of narrative claims.
    before = json.loads((ROOT/'before_sha256.json').read_text())
    protected = {k:hashlib.sha256((REPO/k).read_bytes()).hexdigest()==v for k,v in before.items()
                 if k in ('config.yaml','integration_config.yaml','mpc/mpc_solver.py','risk/monte_carlo.py')}
    (ROOT/'protected_unchanged.json').write_text(json.dumps(protected, indent=2)+'\n')
    (ROOT/'README.md').write_text('\n'.join(lines))
    print(json.dumps(dict(completed=len(final), passed=sum(r['passed'] for r in final), protected=protected)))


if __name__ == '__main__': render()
