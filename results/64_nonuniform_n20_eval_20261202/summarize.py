"""Summarize every preserved normal run; compare each scene directly with all 63 grids."""
from pathlib import Path
from collections import Counter
import csv,json,math,hashlib,subprocess
import numpy as np
from prepare import OUT,ROOT,SRC,REF,PROFILES,save,protected

def read(p):return json.loads(p.read_text())
def summarize():
 history=read(REF/'summary.json');rows=[]
 for d in sorted((OUT/'nominal').glob('*/*_01')):
  if not (d/'summary.json').exists():continue
  tr=read(d/'trial.json');s=read(d/'summary.json')
  ev=[json.loads(x) for x in (d/'controller.jsonl').read_text().splitlines()]
  r=[x for x in ev if x['event']=='result'];clocks=[x for x in ev if x['event']=='watchdog_tick' and x.get('ros',0)>0]
  times=np.array([x['elapsed']*1000 for x in r]);solver=np.array([x['solver_elapsed']*1000 for x in r])
  rtf=(clocks[-1]['ros']-clocks[0]['ros'])/(clocks[-1]['steady']-clocks[0]['steady'])
  cylinder=min(v for v in s['dynamic_gap_estimate_m'].values() if v is not None);wall=s['minimum_wall_gap_estimate_m']
  goal=bool(s['goal_reached'] and s['last_goal_distance_m']<=.1)
  safe=goal and cylinder>=.02 and wall>=.02
  states=[x for x in ev if x['event']=='state' and (not s['goal_stamp'] or x['ros']<=s['goal_stamp'])]
  near=[i for i,x in enumerate(states) if np.linalg.norm(np.array([x['x'],x['y']])-[0,4])<.6]
  terminal=states[near[0]:] if near else []
  terminal_s=s['goal_stamp']-terminal[0]['ros'] if terminal and s['goal_stamp'] else None
  yaw_turn=float(np.sum(np.abs(np.diff([x['yaw'] for x in terminal])))) if terminal else None
  terminal_path=float(np.sum(np.linalg.norm(np.diff([[x['x'],x['y']] for x in terminal],axis=0),axis=1))) if len(terminal)>1 else None
  costs=[x['costs'] for x in r]
  gates=dict(safe_arrival=safe,real_time=rtf>=.99,p95=float(np.percentile(times,95))<85,acceptance=s['acceptance_fraction']>=.99)
  row=dict(profile=tr['profile'],scene=tr['scenario'],N=20,T_s=tr['horizon_s'],dt_schedule=tr['dt_schedule'],
   goal_reached=s['goal_reached'],arrival_sim_s=s['goal_stamp'],truth_goal_distance_m=s['last_goal_distance_m'],
   min_cylinder_gap_m=cylinder,min_wall_gap_m=wall,measured_rtf=rtf,results=len(r),
   worker_p50_ms=float(np.median(times)),worker_p95_ms=float(np.percentile(times,95)),worker_max_ms=float(times.max()),
   solver_p95_ms=float(np.percentile(solver,95)),over85_fraction=float(np.mean(times>85)),over100_fraction=float(np.mean(times>100)),
   accepted_rate=s['acceptance_fraction'],slsqp_success_rate=float(np.mean([x['solver_success'] for x in r])),
   terminal_phase_s=terminal_s,terminal_yaw_rotation_rad=yaw_turn,terminal_path_m=terminal_path,
   decision_variables=sorted(set(x['decision_variables'] for x in r)),**{f'gate_{k}':v for k,v in gates.items()},
   failed_runtime_gates=','.join(k for k,v in gates.items() if not v),
   **{f'J_{k}_mean_per_N':float(np.mean([c[k]/20 for c in costs])) for k in ('goal','control','risk','slack','total')},
   rejection_reasons=s['rejection_reasons'],fallback_counts=dict(Counter(x['fallback_reason'] for x in r)))
  for dt in (.1,.15,.2):
   ref=next(x for x in history if x['dt_s']==dt and x['scene']==row['scene'])
   for key in ('arrival_sim_s','min_cylinder_gap_m','min_wall_gap_m','worker_p95_ms','accepted_rate','slsqp_success_rate'):
    row[f'ref63_dt{dt:.2f}_{key}']=ref[key]
  rows.append(row)
 reference58={}
 for scene in ('dual','mixed','crossing','occlusion'):
  refs=[read(p) for p in (ROOT/'results/58_fragmented_lidar_geometry_20261129/nominal').glob(scene+'*/summary.json')]
  reference58[scene]=(min(v for r in refs for v in r['dynamic_gap_estimate_m'].values() if v is not None), min(r['minimum_wall_gap_estimate_m'] for r in refs))
 for row in rows:
  rc,rw=reference58[row['scene']]
  row['reference58_min_cylinder_m']=rc;row['reference58_min_wall_m']=rw
  row['reference58_clearance_passed']=row['min_cylinder_gap_m']>=rc and row['min_wall_gap_m']>=rw
  baseline=next((x for x in rows if x['profile']=='uniform_2.0s' and x['scene']==row['scene']),None)
  if baseline:
   gain=row['min_cylinder_gap_m']-baseline['min_cylinder_gap_m']
   row['cylinder_gain_vs_same_batch_uniform_m']=gain
   row['cylinder_relative_gain_vs_same_batch_uniform']=gain/baseline['min_cylinder_gap_m'] if baseline['min_cylinder_gap_m']>0 else None
   row['engineering_clearance_gain_passed']=gain>=.05 and row['cylinder_relative_gain_vs_same_batch_uniform'] is not None and row['cylinder_relative_gain_vs_same_batch_uniform']>=.1
  else:
   row['cylinder_gain_vs_same_batch_uniform_m']=None;row['cylinder_relative_gain_vs_same_batch_uniform']=None;row['engineering_clearance_gain_passed']=False
  save(OUT/'nominal'/row['profile']/f'{row["scene"]}_01'/'acceptance.json',row)
 save(OUT/'summary.json',rows)
 if rows:
  with (OUT/'summary.csv').open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader()
   for r in rows:w.writerow({k:json.dumps(v) if isinstance(v,(dict,list)) else v for k,v in r.items()})
 decisions=[]
 for profile in PROFILES:
  rr=[r for r in rows if r['profile']==profile];by={r['scene']:r for r in rr}
  complete=len(rr)==4
  base_pass=complete and all(all(r[f'gate_{k}'] for k in ('safe_arrival','real_time','p95','acceptance')) for r in rr)
  target=dict(occlusion_arrival_26s=complete and by['occlusion']['arrival_sim_s'] is not None and by['occlusion']['arrival_sim_s']<=26,
   dual_p95_85ms_and_slsqp99=complete and by['dual']['worker_p95_ms']<85 and by['dual']['slsqp_success_rate']>=.99,
   crossing_clearance_gain=complete and by['crossing']['engineering_clearance_gain_passed'],
   mixed_clearance_gain=complete and by['mixed']['engineering_clearance_gain_passed'])
  decisions.append(dict(profile=profile,completed=len(rr),safe_arrivals=sum(r['gate_safe_arrival'] for r in rr),
   runtime_gates_all_passed=base_pass,targets=target,all_stage3_targets_passed=base_pass and all(target.values())))
 save(OUT/'decisions.json',decisions)
 assert protected()==read(OUT/'protected_sha256.json'),'Main workspace changed'
 report=['# 阶段三：N=20 非均匀时间网格隔离验证',
  '目录名沿用用户方案 `64_nonuniform_n20_eval_20261202`，实际实施与仿真日期为 2026-12-03。仅实施阶段三，不合入主线、不开展阶段四、不录制视频。',
  f'本批已完成 {len(rows)}/12 轮；安全到达 {sum(r["gate_safe_arrival"] for r in rows)}/{len(rows)}。全部结果与原始失败均保留。',
  '## 三档设计与不变项',
  'uniform_2.0s：20×0.10 s；nu_8x010_12x020：8×0.10+12×0.20 s，T=3.2s；nu_6x010_14x020：6×0.10+14×0.20 s，T=3.4s。N=20、在线40个控制决策量。前3步恒为0.10s，执行前缀0.30s、命令周期50ms、租约100ms。速度上限0.28m/s、q_acc=0.40m/s²，RTF=1。',
  '沿用58当前主线的Supervisor/预测截止保护：请求solve_budget=0.15s，prediction_solve_budget保留85ms上限并扣除100ms租约与20ms调度；worker继续扣除排队时间，ShadowEngine的0.9预算系数保持，escape默认85ms、static默认120ms。观测有效期0.30s。未沿用62/63为慢速或粗步实验添加的RTF预算放宽及调度储备特例。因此与63是历史参考对比，而同批uniform行是主要对照。',
  '雷达KF和基准CV过程噪声仍为A(0.10)、Q(0.10,q_acc)。远端0.20s用两个原有0.10s子步，机器人状态与障碍后验先按原有规则对齐，再取非均匀节点。相同物理时刻的均值/协方差误差<1e-12；不假设所有后验/时域的粗步膨胀恰好都是26%。风险采样、损失、theta、谱权重、目标函数、KS、机会约束和惩罚权重不变。J_control不乘h；h仅用于动力学和从状态差分复算控制。',
  '热启动在旧控制时间中点上对t_mid+0.10s插值，动态slack同索引插值，再进行逐节点h投影；均匀网格走原old[k+1]精确分支。静态可达半径、终点初值和4s恢复包络按物理累计时间处理。原近端保留计划复检仍用0.10s。',
  '## 逐轮结果',
  '|配置|场景|到达/s|圆柱/墙净距/m|P95/ms|采纳率|SLSQP收敛|RTF|未过运行门槛|\n|---|---|---:|---:|---:|---:|---:|---:|---|']
 if len(rows)==12:
  lookup={(r['profile'],r['scene']):r for r in rows}
  a=lookup[('nu_8x010_12x020','dual')];b=lookup[('nu_6x010_14x020','dual')]
  cross=lookup[('nu_8x010_12x020','crossing')];mixed=lookup[('nu_8x010_12x020','mixed')]
  occ=lookup[('nu_8x010_12x020','occlusion')];occ34=lookup[('nu_6x010_14x020','occlusion')]
  conclusion=(f'**结果：12/12安全到达、全部RTF≥0.99、采纳率100%、所有worker P95<85ms；两种非均匀方案均未通过全部阶段三目标。** '
   f'3.2s更适合作为后续优化起点：crossing/mixed圆柱净距较同批2s分别提高{cross["cylinder_relative_gain_vs_same_batch_uniform"]:.1%}/{mixed["cylinder_relative_gain_vs_same_batch_uniform"]:.1%}，'
   f'occlusion到达{occ["arrival_sim_s"]:.2f}s，dual P95={a["worker_p95_ms"]:.1f}ms，但dual原始SLSQP收敛率仅{a["slsqp_success_rate"]:.1%}（目标≥99%）。'
   f'3.4s的dual收敛率为{b["slsqp_success_rate"]:.1%}，occlusion为{occ34["arrival_sim_s"]:.3f}s，略超预先声明的26s上限。主线不合入。')
  report.insert(2,conclusion)
 for r in rows:
  arrival=f'{r["arrival_sim_s"]:.2f}' if r['arrival_sim_s'] is not None else '超时'
  report.append(f'|{r["profile"]}|{r["scene"]}|{arrival}|{r["min_cylinder_gap_m"]:.3f}/{r["min_wall_gap_m"]:.3f}|{r["worker_p95_ms"]:.1f}|{r["accepted_rate"]:.2%}|{r["slsqp_success_rate"]:.2%}|{r["measured_rtf"]:.4f}|{r["failed_runtime_gates"] or "通过"}|')
 report+=['## 预先声明的验收与结论',
  '安全到达：真值终点误差≤0.10m、圆柱和墙体表面净距均≥0.02m。实时运行：RTF≥0.99、worker P95<85ms、采纳率≥99%。阶段三目标：occlusion到达≤26s；dual P95<85ms且SLSQP成功率≥99%；crossing/mixed相对同批uniform圆柱净距同时增加≥0.05m和≥10%。后两项是预先声明的工程幅度门槛，不是统计显著性检验。',
  *[f'- {d["profile"]}：完成{d["completed"]}/4，安全{d["safe_arrivals"]}/4，运行门槛全部通过={d["runtime_gates_all_passed"]}，阶段三全部目标通过={d["all_stage3_targets_passed"]}；分项目标={d["targets"]}。' for d in decisions],
  '此外，summary.csv/json单独列出58号同场景正常3轮的历史最低圆柱/墙净距及reference58_clearance_passed。3.2s的dual墙距约0.576m，略低于58历史最低约0.578m，因此也不能宣称完全满足原先的不弱于58净距标准。uniform只是对照，不要求其相对自身产生净距增益。',
  '每档每场景仅1轮，ROS调度和随机采样次数随轨迹变化；不能据此宣称普遍最优或拆分单独因果。终点阶段从首次进入0.6m范围到goal事件，包含离开范围再返回；terminal_yaw_rotation_rad累计该阶段绝对转角，不能把它直接当作完整圆圈数。',
  '## 与63号的直接对比',
  '`summary.csv/json` 每个新结果均包含同场景63号dt=0.10/0.15/0.20的到达、圆柱/墙净距、P95、采纳率和SLSQP成功率参考列。63号旧CSV/JSON/原始数据未修改。主比较以同批uniform基线为准。',
  '## 可复核交付',
  '`gates.log`、`pytest.log`：67项硬门槛与579项完整回归；`mathematical_validation.json`量化最大梯度误差约1.26e-6，均匀退化及CV等价实测误差为0；早期遥测兼容/测试启动问题保存在旧failure日志，均发生于Gazebo前。`cost_recomputation.json`：逐result五项代价恒等式、非均匀h控制差分及CV末端复算。`screening_metrics.png`、`trajectories.png`：静态汇总图。',
  '`protected_sha256.json`、`source_audit.json`、`experimental_diff.patch`：主工作区原状与隔离差分；`frozen_source_sha256.json`及每轮source_sha256：实验冻结源码。`verification.json`：40维、三步0.30s、租约与日志完整性。`nominal/`保留12轮controller.jsonl、recording.jsonl、配置、summary及outcome。',
  '运行 `./reproduce.sh` 重建汇总与审计；`./reproduce.sh --run-new /绝对路径/全新空目录` 在全部测试通过后执行新12轮，不覆盖任何旧尝试。源代码已冻结在experiment_src中；无需改主线或安装新的运行包。历史HUD/视频不变；本批无GUI，不扩展主线HUD的非均匀时域显示。']
 (OUT/'README.md').write_text(''.join(p+'\n' if p.startswith('|') else p+'\n\n' for p in report))
 print(json.dumps(decisions,indent=2))
 return rows
if __name__=='__main__':summarize()
