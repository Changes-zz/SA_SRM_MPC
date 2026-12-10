"""Produce the reviewable Stage 4 report without changing or selecting raw trials."""
import json
from pathlib import Path
from prepare import OUT,REF,save
from summarize import main
cur,old,groups,comparisons,decision=main()

def f(x,n=2):return '缺失' if x is None else f'{x:.{n}f}'
def pct(x):return '缺失' if x is None else f'{x:.1%}'
def pair(a,key,n=3):return f'{f(a[key+"_mean"],n)} / {f(a[key+"_worst"],n)}'
def get(version,g,s):return next(a for a in groups if (a['version'],a['group'],a['scene'])==(version,g,s))
audit=json.loads((OUT/'cost_recomputation.json').read_text()) if (OUT/'cost_recomputation.json').exists() else {}
verify=json.loads((OUT/'verification.json').read_text()) if (OUT/'verification.json').exists() else {}
lines=['# 阶段四：3.2 s 非均匀网格的 16 轮加噪、延迟与重复验收（2026-12-03）','',
 f'**已完成 {decision["completed"]}/16 轮，安全到达 {decision["safe_arrivals"]}/16，安全与实时联合门槛通过 {decision["all_trial_gate_passes"]}/16。主线未合入。**','',
 '对象为 `nu_8x010_12x020`：8×0.10 s + 12×0.20 s，T=3.2 s，N=20、40个控制量；v_max=0.28 m/s、RTF=1.0、q_acc=0.40 m/s²。前3步0.10 s，hold=0.30 s、lease=0.10 s、命令周期50 ms。请求solve_budget=0.15 s，原58预测求解上限85 ms、排队扣时及ShadowEngine的0.9系数原样保留；escape=85 ms，观测有效期0.30 s。','',
 '仅在 `experiment_src/` 运行阶段三冻结代码；相对阶段三唯一源码变化是在请求日志加入实际静态障碍数组，便于独立复算，不修改求解、风险、感知或控制行为。主工作区原有变更均保留。','',
 '## 判定','',
 f'- 安全16/16：{decision["safety_16_of_16"]}。定义为到达、终点误差≤0.10 m、全部预期障碍都有真值覆盖且最小圆柱/墙体表面净距均≥0.02 m。',
 f'- 每轮RTF≥0.99、worker P95<85 ms、采纳率≥99%：{decision["runtime_passes"]}/16。',
 f'- 与58号按工况/场景的到达均值及最差值、圆柱/墙净距均值及最低值、P95均值及最高值、采纳率均值及最低值均不退步：{decision["historical58_group_non_regression"]}。这是保守的工程比较，不是统计显著性结论。',
 f'- 完整性审计：{verify.get("passed",False)}；全部五项代价独立复算：{audit.get("passed",False)}（{audit.get("checked_frames",0)}帧）。',
 f'- 具备合入评审条件：{decision["eligible_for_merge_review"]}。是否合入仍由用户决定，本任务没有修改或启用主线配置。','']
if cur:
 worst=min(cur,key=lambda r:r['raw_slsqp_success_rate'] if r['raw_slsqp_success_rate'] is not None else 2)
 lines += [f'本批最低原始SLSQP收敛率：{worst["trial"]}，{pct(worst["raw_slsqp_success_rate"])}；其budget_candidate占比为{pct(worst["budget_candidate_fraction"])}。安全采纳率和原始SLSQP收敛率分开报告。','']
if not decision['eligible_for_merge_review']:
 lines+=['**结论：尚不满足原阶段四的全面不退步要求，保留为隔离实验，不建议作为正式配置合入。** 完整退步项见 `comparison.csv/json`，所有原始轮次均保留。','']
lines+=['## 16轮逐轮结果','',
 '|工况/场景/轮次|安全|到达耗时/s|终点误差/m|圆柱/墙净距/m|worker P95 / Max ms|采纳率|原始SLSQP|预算候选|RTF|',
 '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
for r in cur:
 lines.append(f'|{r["trial"]}|{"通过" if r["safe_arrival"] else "失败"}|{f(r["arrival_s"])}|{f(r["terminal_error_m"],4)}|{f(r["min_cylinder_gap_m"],3)} / {f(r["min_wall_gap_m"],3)}|{f(r["worker_p95_ms"],1)} / {f(r["worker_max_ms"],1)}|{pct(r["acceptance_rate"])}|{pct(r["raw_slsqp_success_rate"])}|{pct(r["budget_candidate_fraction"])}|{f(r["measured_rtf"],4)}|')
lines+=['','到达耗时统一为goal事件ROS时刻减首个控制请求ROS时刻，与58报告一致；另存goal_stamp绝对仿真时刻。正常每场景3轮，扰动每场景1轮。安全净距用完整录制段进行独立几何评估，圆柱真值只用于事后审计。','',
 '## 与58号的均值和最差值对照','',
 '下表每格为“均值 / 最差值”：到达和P95取最大值为最差，净距取最小值为最差。正常组每格3轮，扰动组每格1轮。','',
 '|工况/场景|版本|安全|到达/s|圆柱净距/m|墙净距/m|worker P95/ms|',
 '|---|---|---:|---:|---:|---:|---:|']
for c in comparisons:
 for v in ('58','stage4'):
  a=get(v,c['group'],c['scene'])
  lines.append(f'|{c["group"]}/{c["scene"]}|{v}|{a["safe_arrivals"]}/{a["trials"]}|{pair(a,"arrival_s",2)}|{pair(a,"min_cylinder_gap_m")} |{pair(a,"min_wall_gap_m")}|{pair(a,"worker_p95_ms",1)}|')
lines+=['','![安全、时间与净距对照](validation_overview.png)','',
 '|工况/场景|版本|采纳率均值/最低|SLSQP均值/最低|预算候选均值/最高|worker Max均值/最高 ms|',
 '|---|---|---:|---:|---:|---:|']
for c in comparisons:
 for v in ('58','stage4'):
  a=get(v,c['group'],c['scene'])
  pp=lambda k:pct(a[k+'_mean'])+' / '+pct(a[k+'_worst'])
  lines.append(f'|{c["group"]}/{c["scene"]}|{v}|{pp("acceptance_rate")}|{pp("raw_slsqp_success_rate")}|{pp("budget_candidate_fraction")}|{pair(a,"worker_max_ms",1)}|')
lines+=['','58原始日志没有`solver_success`字段，历史SLSQP数值由`status==0`且无budget/escape回退重建，并在CSV标为historical proxy；新数据直接使用`solver_success`。预算候选比例分母为全部result帧，含拒收。58未记录五项cost的完整输入和分项，因此历史cost保持缺失，不编造对照。','',
 '![求解器与采纳对照](solver_health.png)','',
 '## 噪声、延迟与重复口径','',
 '逐单元核对58原始`trial.json`：nominal的noise=0、delay=0、seed=1；impaired的noise=0.01 m、delay=0.05 s，crossing/dual/mixed/occlusion种子分别4401/4501/4601/4701。单轮墙钟时限90 s；occlusion到达后继续8 s，其他到达即停。场景、起终点、地图和后处理评估器保持。','',
 '58是历史批次，ROS启动相位、调度和闭环所消费的扫描序列不会逐帧相同；同种子不代表逐帧严格配对。三轮正常样本和一轮扰动样本只能支持本批工程筛查，不能建立普遍安全或统计显著优势。','',
 '用户曾要求暂停：前两轮mixed完整保留，第三轮在100个result帧后被用户中断、尚未到达。原始中断尝试完整保存在`interrupted_user_pause/nominal/mixed_03/`。用户明确恢复后，该单元重新启动并标注恢复原因；共16轮完整验收+1次用户中断尝试，没有依据好坏挑选重跑。`pause_state.json`和`interrupted_attempt.json`保留证据。','',
 '## 全帧五项代价复算与源码保护','',
 '从每个请求的实际状态、动态后验、静态障碍、previous控制和plan_id重建随机种子。CV仅用原A(0.10)/Q(0.10)细步推进到相同物理时刻；风险采用受保护的原始逐障碍/逐时刻`random_loss`与`spectral_risk`公式，不调用实验求解器或batched_risk。J_goal与J_control用原公式，控制由非均匀h状态差分还原；动态/静态松弛从几何侵入深度重建，再独立相加J_total。','',
 '`cost_recomputation_frames.csv`保留每帧重算值及误差；`cost_recomputation.json`列绝对容差、每轮最大误差及失败列表。复算覆盖采纳和拒收结果；用户中断尝试不冒充完整验收轮次。','',
 f'本批运行前67项数学与安全门槛、579项完整回归通过；`mathematical_validation.json`保留梯度误差、均匀退化和CV等价误差。保护主文件{verify.get("protected_file_count","待审计")}份，实际40维、三控制量/0.30 s执行前缀、0.10 s租约、85 ms请求预算上限逐日志核验。`protected_sha256.json`、`initial_git_state.json`、`verification.json`、`source_audit.json`及逐轮源码SHA保留工作区原状与隔离证据。','',
 '## 交付与复现','',
 '- `summary.csv/json`：16轮逐轮结果及58同名历史单元的数值差；`reference58_summary.csv/json`：直接从58原始日志重建的16轮。',
 '- `aggregate.csv/json`：均值、最差值；`comparison.csv/json`：每项对58差值及不退步判定；`decisions.json`：门槛与合入资格。',
 '- `validation_overview.png`、`solver_health.png`、`trajectories.png`：完整批次可视化。',
 '- `nominal/`和`impaired/`：全部原始controller/recording、配置、命令、结果和评估日志；`interrupted_user_pause/`：中断原样留档。',
 '- `experimental_diff.patch`：相对主线的隔离源码差分；`reproduce.sh`：从已有原始数据重建汇总、审计及图表。`reproduce.sh --run-new /绝对路径/全新空目录`执行新16轮原始试验，不覆盖旧尝试；外部新目录的派生报告需要另行处理。','']
if decision['video_gate_passed']:
 
 manifest=OUT/'videos_manifest.json'
 if manifest.exists():
  vv=json.loads(manifest.read_text());lines += [f'按用户明确要求，即使部分指标弱于58，仍补录了{len(vv)}段原生RViz HUD对比视频。每段左侧为58策略均匀2.0 s，右侧为非均匀3.2 s；合成3840×1080、20fps，首个请求近似对齐。这是8轮另外运行的展示，不替代任何正式验收数据。详见[视频说明与入口](videos/README.md)。','',*['- ['+v['scene']+'](videos/'+Path(v['path']).name+')' for v in vv],'']
 else:lines+=['16轮安全与实时及完整性门槛已过；补录视频状态另见`videos/README.md`。主线合入仍等待用户基于对照结果决定。','']
else:
 lines+=['本批尚未全部通过安全、实时和完整性联合门槛，按用户要求尚不触发4段高清HUD对比视频补录；既有视频未改。','']
media_cost_path=OUT/'media_cost_recomputation.json'
media_verify_path=OUT/'media_verification.json'
if media_cost_path.exists() and media_verify_path.exists():
 mc=json.loads(media_cost_path.read_text());mv=json.loads(media_verify_path.read_text())
 lines += [f'展示补充审计：8轮共{mc["checked_frames"]}帧五项代价独立复算通过={mc["passed"]}；4段视频整段解码、原生1080p、HUD真实结果关联与正式16轮原始数据未变核验通过={mv["passed"]}，见`media_verification.json`。','']
lines+=['![全部轨迹](trajectories.png)','']
(OUT/'README.md').write_text('\n'.join(lines))
print('Wrote complete Stage 4 README')
