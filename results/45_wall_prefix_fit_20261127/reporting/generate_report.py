#!/usr/bin/env python3
"""Generate the round report from preserved summaries; never infer missing runs."""
from pathlib import Path
import json,os
r=Path(__file__).resolve().parents[1];repo=r.parents[1]
a=json.loads((r/'assessment.json').read_text())
doc=repo/'docs/04_实验报告与记录/07_墙体场景/scene1_wall_prefix_fit_20261127/REPORT.md';doc.parent.mkdir(parents=True,exist_ok=True)
def link(p):return os.path.relpath(p,doc.parent)
def aggregate(group):
 runs=a[group]['runs'];s=list(runs.values())
 gaps=[v for t in s for v in list(t['dynamic_gaps'].values())+[t['wall_gap']]] if s else []
 return dict(count=len(s),arrived=sum(t['arrival'] for t in s),minimum_gap=min((v for v in gaps if v is not None),default=None),
  minimum_acceptance=min((t['acceptance'] for t in s if t['acceptance'] is not None),default=None),
  maximum_p95=max((t['p95'] for t in s if t['p95'] is not None),default=None),
  hard_failed=sum(bool(t['hard_failures']) for t in s),perception_failed=sum(bool(t['perception_failures']) for t in s))
def f(x,fmt='.3f'):return '缺测' if x is None else format(x,fmt)
agg={g:aggregate(g) for g in ('final','impaired')}
lines=['# scene1 前缀硬余量与稀疏圆拟合复测（2026-11-27）','',
 f'[原始数据]({link(r)}/) · [预设门槛]({link(r/"CRITERIA.md")}) · [机器评估]({link(r/"assessment.json")}) · [冻结源码]({link(r/"snapshot_final")}/)','',
 '## 结论','',
 '**本轮未封板，工作区保留未验收实验候选。** 本轮实际结果如下；图片中的预期提升不能替代测量。真机尚未接入，未执行硬件 dry-run。','',
 '| 组别 | 完成 / 计划 | 到达 | 最小净距估计 m | 最低采纳率 | 最大单轮 P95 ms | 硬门槛失败轮数 |',
 '|---|---:|---:|---:|---:|---:|---:|']
for g,expected in [('final',12),('impaired',4)]:
 s=agg[g];lines.append(f'| {g} | {s["count"]}/{expected} | {s["arrived"]}/{s["count"]} | {f(s["minimum_gap"])} | {f(None if s["minimum_acceptance"] is None else 100*s["minimum_acceptance"],".1f")}% | {f(None if s["maximum_p95"] is None else 1000*s["maximum_p95"],".1f")} | {s["hard_failed"]} |')
lines+=['','采纳率目标为 90%–95%+；95% 以下单列复核，不能以平均数或到达率掩盖净距失败。硬门槛为到达、各障碍净距 ≥0.02 m、P95 <150 ms、匹配 NEES95 覆盖 ≥90%、真实重现捕获及速度上限恢复 ≤1 s。墙体误检、拆圆和容量遗漏另列诊断。','',
 '## 修改与诊断','',
 '1. `integration/solver.py` 保留整个预测时域的 0.1 m 名义净距硬底线，仅前 3 步额外加入 `3*dt*(v_cap+||v_obstacle||)` 相对位移余量。机会净距超出底线部分仍由原有高权重 slack 代价处理。首步 2 cm、slack、独立连续几何、过期和输入约束守卫保持原实现。',
 '2. 墙体动态 profile 的圆拟合径向 RMS 上限设为 0.025 m，横向点集标准差下限设为 0.010 m。保持 `circles_from_visibles=true`、真实点最小二乘拟合、半径与墙背侧筛选。',
 '3. 单改上述阈值仍有 1.9 s 重现延迟：0.025/0.010 与 0.030/0.008 两组、以及临时关闭完全可见筛选的对照均未解决。诊断发现原补丁硬编码至少 6 点才拟合，而当前仿真雷达仅 360 束，约 1°/束，4–4.5 m 处圆柱仅约 5–6 个返回点。新增向后兼容 `min_circle_fit_points`：默认 6、下限 4，当前 profile 用 4。默认六点配置不变，三点不能绕过最低限制。',
 '4. 编译实际 C++ 检测例程的回归覆盖五点含噪圆弧、六点默认拒绝、噪声直墙拒绝、三点拒绝。未修改 ftol、85 ms 内部截断、外部 150 ms 预算或变量结构；未重新采用上一轮失败的预算/提交调参。',
 '',f'探索失败数据完整保存在 [exploration]({link(r/"exploration")}/)，不计入正式 12+4 轮。补充点数修复后重新做三组 shadow，再冻结 104 份源码/资源及提取器源码；各轮记录实际库哈希。','',
 '## 最终 shadow','',
 '| 组别 | 近似可见样本 | 原始单圆 | 拆圆 | 未匹配动态 | 靠墙未匹配动态 | 静态容量遗漏 | NEES95 覆盖 | P95 ms |',
 '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
for g in ('mixed_shadow','restored_occlusion_shadow','noisy_shadow'):
 for name,t in a[g]['runs'].items():
  c=t['counts'];lines.append(f'| [{g}]({link(r/name)}/) | {c.get("visible_truth_samples",0)} | {c.get("visible_raw_single",0)} | {c.get("visible_raw_split",0)} | {c.get("unmatched_dynamic_samples",0)} | {c.get("unmatched_dynamic_near_wall_samples",0)} | {c.get("static_capacity_omitted",0)} | {f(t["nees"]*100,".1f")}% | {f(t["p95"]*1000,".1f")} |')
lines+=['','固定视角反复遮挡以中心视线由墙挡住→可见为起点，逐次核对 active 真值匹配；初次出生另列。速度上限提前恢复不能当成重现识别证据。','',
 '| 事件 | 中心重现仿真时间 s | active 捕获延迟 s | 上限恢复延迟 s | 重现前已恢复上限 |','|---|---:|---:|---:|---|']
for t in a['restored_occlusion_shadow']['runs'].values():
 for ev in t['reappearances']:
  label='重现' if ev['is_reappearance'] else '首次出现'
  lines.append(f'| {label} | {f(ev["wall_reappearance_stamp"])} | {f(ev["active_latency_s"])} | {f(ev["cap_recovery_latency_s"])} | {ev["cap_already_base"]} |')
lines+=['','## 全部独立闭环轮次','',
 '| 组别/场景 | 到达 | 采纳率 | 动态最小净距 m | 墙净距 m | P95 ms | NEES95 | 靠墙未匹配动态 | 拆圆 | 硬失败项 |',
 '|---|---|---:|---:|---:|---:|---:|---:|---:|---|']
for g in ('final','impaired'):
 for name,t in a[g]['runs'].items():
  c=t['counts'];gap=min((v for v in t['dynamic_gaps'].values() if v is not None),default=None)
  lines.append(f'| [{name}]({link(r/name)}/) | {"是" if t["arrival"] else "否"} | {f(None if t["acceptance"] is None else t["acceptance"]*100,".1f")}% | {f(gap)} | {f(t["wall_gap"])} | {f(t["p95"]*1000,".1f")} | {f(None if t["nees"] is None else t["nees"]*100,".1f")}% | {c.get("unmatched_dynamic_near_wall_samples",0)} | {c.get("visible_raw_split",0)} | {", ".join(t["hard_failures"]) or "无"} |')
lines+=['','![逐轮采纳、净距与耗时]('+link(r/'figures/trials.png')+')','',
 '## 感知与拒收明细','',
 '下面保留未匹配/缺失、静动态分类与求解拒收计数。计数单位是目标-帧或事件，不是独立障碍数量；几何可见性用墙盒与三条射线近似，部分可见不保证有足够点完成圆拟合。','',
 '| 轮次 | 近似可见但无原始圆 | 全部未匹配动态 | 静柱 active 为动态 | 运动柱被归静态 | 静态容量遗漏 | 动态容量遗漏 |',
 '|---|---:|---:|---:|---:|---:|---:|']
for g in ('final','impaired'):
 for name,t in a[g]['runs'].items():
  c=t['counts'];cl=t['classification'];lines.append(f'| {name} | {t["raw_missing_approx"]} | {c.get("unmatched_dynamic_samples",0)} | {cl.get("r3_static",{}).get("active_static_as_dynamic",0)} | {sum(v.get("moving_as_static",0) for v in cl.values())} | {c.get("static_capacity_omitted",0)} | {c.get("dynamic_capacity_omitted",0)} |')
lines+=['','求解拒收原因（监督层计数；底层 fallback 另见每轮 controller.jsonl）：','']
for g in ('final','impaired'):
 for name,t in a[g]['runs'].items():lines.append(f'- `{name}`：`{json.dumps(t["rejections"],ensure_ascii=False)}`。')
lines+=['','## 同版本、复现与边界','',
 '正式组顺序独立启动，世界停止后才离线评估，没有将全量测试/离线评估与下一轮性能实验并行。使用 `--continue-after-failure` 完成诊断矩阵；失败保留，继续仿真不表示验收通过。',
 '', '```bash','source /opt/ros/humble/setup.bash','source /home/changes/Research/perception_ws/install/setup.bash','source runtime_ros/install/setup.bash','python3 sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py --output results/my_prefix_nominal --repetitions 3','python3 sa_srm_mpc_ros/tools/run_wall_dynamic_suite.py --output results/my_prefix_impaired --repetitions 1 --impaired','```','',
 '提取器需依序应用五份补丁并重建；见[运行指南](../../../06_场景验证/墙体与动态验证.md)。轻扰动采用有限有效测距 0.01 m 标准差 Gaussian 噪声、保留采集时间戳、仿真时间 50 ms 延迟；可靠 QoS relay 的收发/丢帧/实际年龄统计见机器评估。',
 '', '正常 L 墙使用同一合法路径、峰值速度 0.45 m/s、峰值加速度 0.3375 m/s²、CV 基础 q=0.4，不代替高机动压力测试。净距为 0.3 m 机器人圆与真实 0.2 m 目标圆、采样轨迹分段线性插值估计；墙体用地图占用盒。未包含接触传感器、定位误差或采样间加速度界。NEES 只统计门控匹配样本，漏检另报。',
 '', '真机仅完成[无驱动接入准备](../../../06_场景验证/真机无驱动准备.md)与源码分支核对；没有实际实车输入、话题/TF 映射和硬件运行证据，未执行真机 dry-run。',
 '', '## 回归与剩余工作','', '具体回归、同版本校验和最终验收判定见本轮 validation.json；若存在硬门槛失败或显著低采纳率，本轮保持未封板。']
lines += ['', '本轮未封板。工作区保留本轮请求的实验候选，冻结快照和失败数据均可复核；不能将当前控制器当作已验收的运动基线。launch 默认仍为禁驱动/影子模式。', '',
 '### 失距与低采纳率复核', '',
 '无噪声 `dual_02` 在 t=22.6558 s 达到最小动态净距 −0.017866 m：机器人圆心约 (−0.2954, 1.6821)，r3_a 圆心约 (−0.2953, 1.2000)，中心距离约 0.4821 m，小于两圆半径和 0.5 m。该轮共有 66 次 static_solve_budget；最接近前后目标持续作为 active 动态轨迹匹配，没有出现失联或被归静态。邻近结果持续超时拒收，车辆进入扫掠路径后仅制动并不足以避免目标接近。完整事件邻域保存在 diagnostics.json。', '',
 '这说明本轮的前三步硬余量、后续 0.1 m 均值底线，尚不足以确保实际闭环始终留有可执行的安全退路。它也不能用来证明原来的全部拒收都是数学无解；本轮仍实际触发 85 ms 截断、求解失败和连续几何守卫。按本轮要求未再调整 ftol、预算或变量消元，也没有降低独立守卫来追求采纳率。', '',
 'crossing 三轮采纳率 66.1%–73.3%，mixed 三轮 68.9%–73.8%，不是可忽略的少量贴墙等待；11/16 轮低于 90%。下一步需要对照实际进入扫掠带前的最后可执行计划、备用制动占位、候选可行性与静态连续守卫，处理能进入却无法安全等待/退出的状态。本轮没有完成这项闭环修复。', '',
 '### 运动感知仍有残留', '',
 '最终静止 shadow 均未出现未匹配动态或拆圆，但运动组无噪声仍有 156 个未匹配动态样本（137 个近墙）、1 个近似可见拆圆；轻扰动组有 83 个未匹配动态样本（76 个近墙）、1 个拆圆。未匹配来源复核显示多数相关 ID 在整个录制中从未匹配真实圆柱，不能全部解释为真实目标滑行。例如加噪 mixed 的 lidar_3 有 15 个 active 和 24 个 coasting 未匹配样本；无噪声 mixed_03 的静柱出现 10 个 active 被归动态样本，加噪 mixed 为 1 个。详见 unmatched_origins.json。', '',
 '因此尚未达到墙体零动态误检、加噪不拆圆/漏检的目标。来源审计仍是 0.6 m 门控几何关联，不是真实身份标签；表中的运动柱被归静态按模型名计数，包含往返端点低速期，不能逐帧直接等同错误分类。需要进一步区分局部墙弧/墙角、短暂伪拟合和真正低速圆柱，保持真实目标几何。', '',
 '### 验证记录', '',
 '457 项回归全部通过（0 跳过，3 条既有 SciPy bounds clipping 警告）。五份补丁可依序从干净外部上游重建，并与实际运行副本源码逐字节一致。16 轮控制源码、配置和提取器库哈希一致，104 个冻结文件与当前工作区一致；这些软件核验不代替净距与感知门槛。', '',
 f'[回归日志]({link(r/"tests.log")}) · [同版本审计]({link(r/"validation.json")}) · [失距事件]({link(r/"diagnostics.json")}) · [未匹配来源]({link(r/"unmatched_origins.json")}) · [补丁重建校验]({link(r/"patch_validation.json")})']
doc.write_text('\n'.join(lines)+'\n')
linkpath=r/'REPORT.md'
if not linkpath.exists():linkpath.symlink_to(os.path.relpath(doc,r))
(r/'aggregate.json').write_text(json.dumps(agg,indent=2)+'\n')
print(doc)
