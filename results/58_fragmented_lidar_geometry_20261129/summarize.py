"""Summarise full-variable and condensed-dynamic Gazebo evidence."""
from pathlib import Path
import collections
import importlib.util
import json

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parent / '54_condensed_static_20261129'
FIRST = ROOT.parent / '55_escape_terminal_seeds_20261129'
SPEC = importlib.util.spec_from_file_location('retained_summary', FIRST / 'summarize.py')
MODULE = importlib.util.module_from_spec(SPEC); SPEC.loader.exec_module(MODULE)
collect = MODULE.collect


def main():
    baseline = [r for g in ['nominal', 'impaired'] for r in collect(OLD, g)]
    current = [r for g in ['nominal', 'impaired'] for r in collect(ROOT, g)]
    pilot = collect(ROOT, 'pilot_nominal')+collect(ROOT, 'pilot_impaired')
    (ROOT / 'comparison.json').write_text(json.dumps(baseline+current+pilot, ensure_ascii=False, indent=2)+'\n')
    completion = dict(completed=len(current), expected=16,
        passed=sum(r['passed'] for r in current), complete=len(current)==16,
        safety_passed=len(current)==16 and all(r['passed'] for r in current),
        minimum_cylinder_gap_m=min((r['minimum_gap'] for r in current), default=None),
        minimum_wall_gap_m=min((r['wall_gap'] for r in current), default=None),
        maximum_solve_p95_s=max((r['p95'] for r in current), default=None),
        minimum_acceptance=min((r['acceptance'] for r in current), default=None),
        tests_passed=542, protected_files=20)
    (ROOT / 'completion.json').write_text(json.dumps(completion, indent=2)+'\n')
    lines = ['# A+B、动态松弛消元与雷达碎弧几何修复验证（2026-11-29）', '',
        f'完整批次已完成 {len(current)}/16 轮，安全通过 {sum(r["passed"] for r in current)} 轮。'
        '门槛：到达，所有圆柱及墙体的模型净距均≥0.02m。先导与重复批次分列。', '',
        '## 本轮碎弧几何修复', '',
        '[57动态消元批次](../57_dynamic_slack_condensation_20261129/README.md)16轮中15轮安全通过，但正常mixed_01为−0.094m。'
        '定位到同一扫描中小圆拟合与相邻短弦重复进入静态/动态模型，圆拟合偏小且中心偏移；见frozen_geometry.json。', '',
        '在长墙支持过滤之后、KF更新之前，对至少两段非平行短弦、至少4个端点作平移后的圆最小二乘拟合。'
        '要求条件数≤10、残差≤0.015m、拟合尺寸与原圆/位移均在邻域内，否则原样保留。'
        '新半径同时包住原观测圆和全部支持端点，保留obstacle_detector原有半径膨胀量。'
        '这里不删除任何段；后续仍仅在已有fresh active移动轨迹的整段包含检查通过后去重。'
        '长墙、单线/平行线、独立静态轨迹保持。', '',
        '冻结失败帧21.861s：原圆约(−0.719,1.214), r=0.199m；联合拟合中心约(−0.678,1.207)，'
        '拟合半径约0.220m，恢复原0.05m膨胀后半径约0.272m，短弦端点均被覆盖。'
        '只使用world_raw中的雷达拟合圆/短弦；消息true_radius是obstacle_detector未膨胀的拟合半径，不是Gazebo真值。'
        '该语义见本地obstacle_extractor.cpp:661。', '',
        '![冻结雷达帧的圆与短弦](fragmented_arc_refit.png)', '',
        '## 实现与不变项', '',
        '- A：逃逸触发覆盖`hard_gap <= dyn_gap1 < nominal_gap`，消除原首步不可行死区；'
        '恢复包络沿用55版（前5步hard_gap，随后以4s为恢复目标），撤回56版保留起点余量的候选。'
        '硬底线和escape_better_than_braking保持。',
        '- B：<0.6m近终点的制动、静止转正、低速接近初值，与原初值比较完整目标和完整安全约束后使用；'
        '没有实施方案C，也没有要求控制器强制按某侧绕行。',
        '- 时效：请求预算按预测剩余有效期裁剪，worker扣除排队时间；过期保护和100ms有效租约门槛未降低。',
        '- 任务书目标、KF/预测、损失、谱风险、自适应theta和主配置未改；MPC仍为2s、N=20、非负未来速度。'
        '全量静态解析消元+KS及连续安全检查保留。', '',
        '4s是每次重规划中的储备恢复包络目标，不是延长MPC时域，也不是跨周期倒计时，'
        '不能据此保证闭环4s内恢复完整储备；未侵入名义余量的障碍全时域维持原完整储备。', '',
        '## 为什么增加动态松弛消元', '',
        '[55首批](../55_escape_terminal_seeds_20261129/README.md)16轮中15轮安全通过，加噪dual第一障碍−0.093m；'
        '[56包络修订](../56_escape_reserve_refinement_20261129/README.md)先导通过，但独立重复dual、mixed仍有负间隙，因此撤回。'
        '不能以一次成功认定参数有效。原始失败全部保留。', '',
        '感知多目标输入仍使动态松弛按M×N增加变量。当前在不删除任何动态约束的前提下，精确消去该子问题：', '',
        '```text',
        'min_s lambda_s * sum(s**2),  distance - clearance + s >= 0,  0 <= s <= upper',
        's*(u) = max(0, clearance - distance(u))',
        '等价可行域：distance(u) >= clearance - upper   （逐目标、逐步全保留）',
        '代回代价：lambda_s * sum(max(0, clearance-distance(u))**2)',
        '梯度：-2*lambda_s * sum(s*(u) * gradient(distance(u)))',
        '```', '',
        '这是固定u时的精确最小值与可行域投影，不是改风险权重或放宽机会约束。'
        '在线决策变量只剩40个控制量；动态约束仍为M×20，没有动态Top-K、动态KS或丢弃感知目标。'
        '离线默认仍保留显式动态松弛作为参考。', '',
        '## 算力与数学回归', '',
        '`pytest.log`：542项完整回归通过。新增测试覆盖0/1/4/8目标、与显式最优松弛的目标值一致（1e-12容差）、'
        '所有动态上界的等价可行域、动态/静态联合梯度和约束差分、平方铰链零点。'
        '原首步硬底线、逃逸相对制动、近终点与ROS时效回归同时通过。', '',
        '| 动态目标数 | 原变量数 | 新变量数 | 动态约束数 | 原每迭代/ms | 新每迭代/ms |',
        '|---:|---:|---:|---:|---:|---:|']
    bench = json.loads((ROOT / 'benchmark.json').read_text())
    for count in sorted({r['targets'] for r in bench}):
        a = next(r for r in bench if r['targets'] == count and r['formulation'] == 'explicit')
        b = next(r for r in bench if r['targets'] == count and r['formulation'] == 'condensed')
        lines.append(f'| {count} | {a["variables"]} | {b["variables"]} | {b["constraints"]} | '
                     f'{a["milliseconds_per_iteration"]:.3f} | {b["milliseconds_per_iteration"]:.3f} |')
    lines += ['', '基准为相同目标/样本和几何下的6次迭代、3次计时，见benchmark.py/json；'
        '它度量表示的计算代价，不能替代物理闭环验证。', '', '## 四场景同口径对照', '',
        '正常每场景3轮，扰动每场景1轮（噪声0.01m、扫描延迟0.05s）。速度上限0.28m/s，'
        '同运行器、评估器、场景和种子序列；ROS调度不同，不是逐帧严格配对。'
        '控制器只消费雷达感知障碍，真值仅用于事后独立评估。', '',
        '| 版本 | 批次 | 场景 | 安全通过 | 最小圆柱距/m | 最小墙距/m | 到达/s | 最大P95/ms | 最低接受率 |',
        '|---|---|---|---:|---:|---:|---:|---:|---:|']
    for label, rows in [('54基线', baseline), ('58当前', current)]:
        for group in ['nominal', 'impaired']:
            for scene in ['crossing', 'dual', 'mixed', 'occlusion']:
                rr = [r for r in rows if r['group'] == group and r['scene'] == scene]
                if not rr: continue
                ts = [r['arrival_s'] for r in rr if r['arrival_s'] is not None]
                timing = f'{min(ts):.2f}–{max(ts):.2f}' if ts else '未到达'
                lines.append(f'| {label} | {group} | {scene} | {sum(r["passed"] for r in rr)}/{len(rr)} | '
                    f'{min(r["minimum_gap"] for r in rr):.3f} | {min(r["wall_gap"] for r in rr):.3f} | {timing} | '
                    f'{max(r["p95"] for r in rr)*1000:.1f} | {min(r["acceptance"] for r in rr):.1%} |')
    lines += ['', '## 先导试验（不计入16轮）', '',
              '| 批次 | 场景 | 安全通过 | 最小圆柱距/m | 接受率 | P95/ms | 拒收 |', '|---|---|---:|---:|---:|---:|---|']
    for r in pilot:
        lines.append(f'| {r["group"]} | {r["scene"]} | {r["passed"]} | {r["minimum_gap"]:.3f} | '
                     f'{r["acceptance"]:.1%} | {r["p95"]*1000:.1f} | {r["rejections"] or "无"} |')
    lines += ['', '## dual近终点与接管', '',
        '终点阶段从首次进入0.6m范围起计，包含避障等待及可能离开范围后的返回；'
        '停滞统计为0.1m<距离<0.6m且|v|<0.05m/s的请求间隔，每段封顶0.25s。', '',
        '| 版本/批次/轮次 | 到达/s | 终点阶段/s | 低速停滞/s | B选择 | 求解结果类型 | 拒收 |',
        '|---|---:|---:|---:|---:|---|---|']
    for label, rows in [('54', baseline), ('58', current), ('58先导', pilot)]:
        for r in rows:
            if r['scene'] != 'dual': continue
            total = f'{r["arrival_s"]:.2f}' if r['arrival_s'] is not None else '未到达'
            terminal = f'{r["terminal_s"]:.2f}' if r['terminal_s'] is not None else '无'
            lines.append(f'| {label}/{r["group"]}/{r["trial"]} | {total} | {terminal} | '
                f'{r["terminal_stopped_s"]:.2f} | {r["terminal_seed_count"]} | {r["fallbacks"]} | {r["rejections"] or "无"} |')
    lines += ['', 'B只参与初值竞争，没有做A/B独立消融，不能把整批改善都归因于B。'
        '安全通过也不表示每次SLSQP收敛，预算候选、逃逸候选与拒收均保留；'
        '本轮未改目标函数或加入方案C，不能保证消除所有局部绕行。', '', '## 复核与复现', '',
        '- before/after和SHA256保存关键源码。20份主配置、Stage1、预测、风险模块保持不变；'
        'evaluation.py与solver.py沿用57版精确消元，benchmark数据继承同一求解代码；本轮只改雷达碎弧几何与对应回归。',
        '- source_audit.json核对最终各轮完整源文件与after快照/当前代码：`audit.py --require-complete`。',
        '- 每轮保留controller.jsonl、recording.jsonl、summary.json、trial.json、source_sha256.json。'
        '重建表格与图使用本目录summarize.py、plot_results.py。',
        '- 复现：先source ROS Humble、perception_ws、runtime_ros，再运行本目录 '
        '`reproduce.py --output /tmp/sa_ab_condensed_reproduction`，使用全新输出目录。', '',
        '有限样本与模型净距不构成任意场景全局最优或物理安全证明。', '']
    dual = [r for r in current if r['group']=='nominal' and r['scene']=='dual']
    if dual:
        lines += ['## 实测解读', '',
            f'正常dual目前到达范围 {min(r["arrival_s"] for r in dual):.2f}–{max(r["arrival_s"] for r in dual):.2f}s，'
            '基线47.29–69.53s。不同ROS调度下的重复试验不作逐轮因果配对。', '']
    noisy = [r for r in current if r['group']=='impaired' and r['scene']=='dual']
    if noisy:
        r=noisy[0]
        lines += [f'加噪dual到达用时 {r["arrival_s"]:.2f}s（基线47.41s），'
                  f'终点阶段 {r["terminal_s"]:.2f}s（基线6.01s），近终点低速停滞 {r["terminal_stopped_s"]:.2f}s（基线1.90s）。'
                  '该轮的变化需与上表正常重复一起解读；未做A/B独立消融，不能把改善都归因于B，'
                  '也不能用一个加噪样本保证所有工况都消除终点停滞。', '']
    if current:
        rejects=collections.Counter();outcomes=collections.Counter()
        for r in current:rejects.update(r['rejections']);outcomes.update(r['fallbacks'])
        lines += [f'当前批次总拒收：{dict(rejects) or "无"}；求解结果类型：{dict(outcomes)}。', '']
    if (ROOT / 'validation_overview.png').exists():
        lines += ['![基线与当前表示对照](validation_overview.png)', '']
    (ROOT / 'README.md').write_text('\n'.join(lines))
    print(json.dumps(dict(completed=len(current), passed=sum(r['passed'] for r in current),
                         pilot=[dict(scene=r['scene'],passed=r['passed'],gap=r['minimum_gap'],rejections=r['rejections']) for r in pilot])))


if __name__ == '__main__': main()
