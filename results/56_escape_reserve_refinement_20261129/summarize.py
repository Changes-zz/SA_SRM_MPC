"""Compare the reserve refinement with frozen results/54 and failed results/55."""
from pathlib import Path
import collections
import importlib.util
import json

ROOT = Path(__file__).resolve().parent
FIRST = ROOT.parent / '55_escape_terminal_seeds_20261129'
OLD = ROOT.parent / '54_condensed_static_20261129'
spec = importlib.util.spec_from_file_location('first_summary', FIRST / 'summarize.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
collect = module.collect


def main():
    baseline = [r for g in ['nominal', 'impaired'] for r in collect(OLD, g)]
    failed = [dict(r, version='first_A+B') for g in ['nominal', 'impaired'] for r in collect(FIRST, g)]
    current = [r for g in ['nominal', 'impaired'] for r in collect(ROOT, g)]
    pilot = collect(ROOT, 'pilot')
    (ROOT / 'comparison.json').write_text(json.dumps(baseline+failed+current+pilot, ensure_ascii=False, indent=2)+'\n')
    lines = ['# A+B 恢复包络修订与四场景验证（2026-11-29）', '',
        '**失败候选归档，已撤回该包络起点修订。** 同种子先导通过，但独立重复的加噪dual、mixed均有负间隙，'
        '因此在正常crossing_01完成后停止，其余正常试验未跑。后续见[57求解表示验证](../57_dynamic_slack_condensation_20261129/README.md)。'
        '本页所述代码与534项测试均指冻结版本，不代表后续工作区。','',
        f'当前完整批次完成 {len(current)}/16 轮，安全通过 {sum(r["passed"] for r in current)} 轮。'
        '验收口径：到达终点，所有圆柱与墙体模型净距均 ≥0.02m。', '',
        '## 修正范围', '',
        '沿用方案A（消除首步不可行死区）与B（近终点制动、静止转正、低速接近候选），'
        '保留按预测剩余有效期裁剪求解预算。B只参与完整目标函数与安全检查后的初值竞争。'
        '没有实施方案C，没有改任务书目标函数、预测/SRM公式、两份主配置、前进约束或全量静态解析消元+KS。', '',
        '首批A+B四场景16轮有15轮安全通过，但加噪dual第一障碍净距为−0.093m，见[首批失败档案](../55_escape_terminal_seeds_20261129/README.md)。'
        '回放发现：尚有余量的状态也一律从hard_gap=0.02m恢复，允许多次近距离沿障碍前方移动；'
        '感知半径从约0.209m跳到0.333m后，下一帧首步间隙已为负，只能被硬门槛拒收。'
        '这些输入均来自感知日志，障碍真值只用于事后评估。', '',
        '本次只修订A的恢复包络起点：令g1为不可改变的首步平均表面间隙，c为按当前车速与CV障碍速度计算的非负径向接近速度，'
        'h为前5步时长（默认0.5s），则', '',
        '```text',
        'escape = hard_gap <= g1 < nominal_gap',
        'reserve0 = max(hard_gap, min(d_min, g1 - h * c))',
        '前5步 floor = reserve0；之后线性恢复至 nominal_gap，恢复目标仍为4s。',
        '```', '',
        '扣除接近量是为了允许原有“横向障碍接近、静止车加速逃离”的短暂间隙下降。'
        '直接固定首步间隙会使两项原有合法逃逸回归失败，已弃用（`pytest_targeted.log`）；'
        '修订后这两项与新增余量/接近量测试全部通过。hard_gap、全量静态连续检查及escape_better_than_braking仍强制保留。', '',
        '**MPC预测时域仍为2s/N=20**。4s是每次重规划中的储备恢复包络目标，不是跨周期倒计时，'
        '不能据此保证实际闭环4s内恢复；g1≥nominal_gap时，立即恢复全时域完整名义余量。', '',
        '## 同口径比较', '',
        '正常各场景3轮，扰动各1轮；噪声0.01m、延迟0.05s、场景速度上限0.28m/s。'
        '使用相同运行器和评估器、相同扰动种子序列。ROS调度不同，不是逐帧严格配对试验。', '',
        '| 版本 | 批次 | 场景 | 安全通过 | 最小圆柱距/m | 最小墙距/m | 到达/s | 最大P95/ms | 最低接受率 |',
        '|---|---|---|---:|---:|---:|---:|---:|---:|']
    for label, rows in [('54基线', baseline), ('55首批A+B', failed), ('56修订', current)]:
        for group in ['nominal', 'impaired']:
            for scene in ['crossing', 'dual', 'mixed', 'occlusion']:
                rr = [r for r in rows if r['group'] == group and r['scene'] == scene]
                if not rr:
                    continue
                ts = [r['arrival_s'] for r in rr if r['arrival_s'] is not None]
                timing = f'{min(ts):.2f}–{max(ts):.2f}' if ts else '未到达'
                lines.append(f'| {label} | {group} | {scene} | {sum(r["passed"] for r in rr)}/{len(rr)} | '
                    f'{min(r["minimum_gap"] for r in rr):.3f} | {min(r["wall_gap"] for r in rr):.3f} | {timing} | '
                    f'{max(r["p95"] for r in rr)*1000:.1f} | {min(r["acceptance"] for r in rr):.1%} |')
    lines += ['', '## dual终点阶段、接管与拒收', '',
        '终点阶段从首次进入0.6m范围起到到达，可能包括动态避障等待、离开范围后的返回；'
        '近终点停滞仅累计0.1m<距离<0.6m且|v|<0.05m/s的请求间隔（每段封顶0.25s）。'
        'B选择次数表示使用该初值，不能证明所有后续执行动作仍遵循整段初值。', '',
        '| 版本/批次/轮次 | 到达/s | 终点阶段/s | 低速停滞/s | B选择 | 求解结果类型计数 | 拒收 |',
        '|---|---:|---:|---:|---:|---|---|']
    for label, rows in [('54', baseline), ('55', failed), ('56', current), ('56先导', pilot)]:
        for r in rows:
            if r['scene'] != 'dual':
                continue
            terminal = f'{r["terminal_s"]:.2f}' if r['terminal_s'] is not None else '无'
            total = f'{r["arrival_s"]:.2f}' if r['arrival_s'] is not None else '未到达'
            lines.append(f'| {label}/{r["group"]}/{r["trial"]} | {total} | {terminal} | '
                         f'{r["terminal_stopped_s"]:.2f} | {r["terminal_seed_count"]} | {r["fallbacks"]} | {r["rejections"] or "无"} |')
    lines += ['', '## 接受范围与证据', '',
        '- `pytest.log`：534项完整回归通过；目标函数、动态硬底线、原有逃逸、近终点初值与时效保护均有覆盖。',
        '- `before/after`与对应SHA256保存这次包络修订前后源码；`protected_sources.json`中的21份任务公式/配置文件未动。'
        '`source_audit.json`保存最终批次与当前源码的核对结果。',
        '- 每轮保留原始感知、里程计、事后评估用真值、controller日志、源文件SHA256、trial配置与summary。'
        '先导试验与完整重复批次分列，不能以先导安全到达替代完整批次。',
        '- 安全通过不代表每次SLSQP收敛，budget_candidate/escape_candidate和拒收均单列。'
        'B和A的效果没有做独立消融，不把整批变化归因于B；第二障碍前与终点附近绕行仍需看轨迹，'
        '本轮没有改目标函数或增加方案C来保证消除局部极小。',
        '- 重建：本目录`summarize.py`、`plot_results.py`；源码完整性：`audit.py --require-complete`。',
        '- 复现：先source ROS Humble、perception_ws、runtime_ros，再运行本目录 '
        '`reproduce.py --output /tmp/sa_ab_refined_reproduction`，使用全新输出目录。', '',
        '本批为有限仿真样本，净距基于圆形车体、估计尺寸与采样轨迹插值，不能推导任意环境全局最优或物理安全保证。', '']
    if (ROOT / 'validation_overview.png').exists():
        lines += ['![基线与包络修订对照](validation_overview.png)', '']
    (ROOT / 'README.md').write_text('\n'.join(lines))
    print(json.dumps(dict(completed=len(current), passed=sum(r['passed'] for r in current), pilot=pilot)))


if __name__ == '__main__':
    main()
