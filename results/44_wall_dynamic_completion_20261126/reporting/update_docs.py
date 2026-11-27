from pathlib import Path
root=Path.cwd()
report='docs/04_实验报告与记录/07_墙体场景/scene1_wall_completion_20261126/REPORT.md'
p=root/'README.md';s=p.read_text();a=s.index('**当前工作：');b=s.index('\n## 从哪里开始',a)
s=s[:a]+f'''**当前状态：墙体动态尚未封板。** 本轮求解调参候选 12/12 到达，但 3 轮动态净距估计为负（最低 −0.093 m）；轻度噪声/延迟组 3/4 到达。未通过的求解器与提交时序改动已回退，完整候选代码和失败数据保留。

当前保留重现核销、2.5 s 丢失寿命及正常 L 墙轨迹；回退后 L 墙 3/3 到达、455 项回归通过。固定视角反复遮挡仍有 1.9 s 圆目标捕获延迟，限速提前恢复也不代表目标已重现核销。见[最新报告]({report})和[运行指南](docs/06_场景验证/墙体与动态验证.md)。
''' +s[b:];p.write_text(s)
p=root/'docs/PROJECT_STATUS.md';s=p.read_text().replace('# 项目状态（2026-11-26）','# 项目状态（2026-11-27）')
s=s.replace('最新墙体结果见下，低采纳率与机动 NEES 仍未满足封板条件','最新候选出现负净距，求解/提交调参已回退；尚未封板')
s=s.replace('| scene1 墙体 | 世界/出生坐标接入、纯静态 7/7；最新平滑动态与真实 L 墙各 3 轮共 12/12 到达 | 部分轮次采纳率仍低于 95%，L 墙 NEES 覆盖不足，早期瞬时折返压力测试有负净距失败，尚不能作为通用避障封板。 |', '| scene1 墙体 | 世界/出生坐标接入、纯静态 7/7；本轮候选 12/12 到达，回退后正常 L 墙额外 3/3 | 候选有 3 轮负净距；固定视角重现捕获最高 1.9 s，尚未封板 |')
a=s.index('## 最新墙体与雷达证据');b=s.index('## 历史结果',a)
s=s[:a]+'''## 最新墙体与雷达证据

[2026-11-26—27 修复尝试、回退与复验](04_实验报告与记录/07_墙体场景/scene1_wall_completion_20261126/REPORT.md)：统一候选四类各 3 轮，12/12 到达，但 3 轮动态净距估计为负，最低 −0.093 m；采纳率最低 66.9%，各轮 P95 最大 140.2 ms。轻度扰动 3/4 到达，混合场景超时且净距为负。求解器、集成参数和提交预留已恢复到上一轮冻结版本，失败候选只保存在快照中。

保留随时间扩展的双方唯一重现核销、2.5 s 丢失寿命和正常 L 墙轨迹（理论峰值加速度 0.3375 m/s²，基础 q=0.4）。回退后 L 墙 3/3 到达，匹配 NEES95 覆盖 100%，455 项回归通过。固定视角 shadow 实测 5 次真实重现，active 捕获延迟 0.5–1.9 s；两次超过 1 s。部分上限恢复由丢失假设退出提前触发，不能当成目标已重现或墙后已安全。

这些修改尚不构成完整墙体动态验收，未进入真机运动 dry-run。

''' +s[b:]
s=s.replace('## 历史结果\n', '## 历史结果\n\n- [上一轮墙体动态修复](04_实验报告与记录/07_墙体场景/scene1_wall_dynamic_20261126/REPORT.md)：12/12 到达、最小动态净距估计 0.116 m；低采纳率和高加速度 L 墙 NEES 问题为当时尚未解决项。\n')
a=s.index('## 下一步');s=s[:a]+'''## 下一步

1. 处理单动态/混合贴墙停车后的局部不可行与制动占位冲突，保持物理底线并对齐优化与连续守卫；仅调 ftol/budget 未解决问题。
2. 处理部分遮挡时原始圆提取延迟；扩展重现门控只有单元测试覆盖，实测核销计数为零的场景不能作为该分支验证。
3. 处理轻噪声下静柱 active 被归为动态的样本；保留完整误分类、遗漏和匹配条件统计。
4. 新版本须重新通过 12 轮独立闭环与轻度扰动检查，再进入真机无驱动 dry-run；此前高机动折返失败不因正常 L 墙 NEES 改善而失效。
''';p.write_text(s)
for name,target in [('docs/README.md','04_实验报告与记录/07_墙体场景/scene1_wall_completion_20261126/REPORT.md'),('docs/04_实验报告与记录/README.md','07_墙体场景/scene1_wall_completion_20261126/REPORT.md'),('docs/04_实验报告与记录/07_墙体场景/README.md','scene1_wall_completion_20261126/REPORT.md')]:
 p=root/name;s=p.read_text();anchor='## 当前先看\n' if name=='docs/README.md' else None
 entry=f'- [2026-11-27 求解候选失败、回退与 L 墙复验]({target})：负净距、未达标采纳率、反复遮挡与全部剩余问题。\n'
 if anchor:s=s.replace(anchor,anchor+'\n'+entry,1)
 else:
  first=s.index('\n- ');s=s[:first]+'\n'+entry+s[first:]
 p.write_text(s)
p=root/'docs/结果目录说明.md';s=p.read_text().replace('| [43_wall_dynamic_fix_20261126]', '| [44_wall_dynamic_completion_20261126](../results/44_wall_dynamic_completion_20261126/) | 未通过的求解候选、回退、L 墙复验与轻扰动诊断 |\n| [43_wall_dynamic_fix_20261126]');p.write_text(s)
p=root/'docs/06_场景验证/墙体与动态验证.md';s=p.read_text();a=s.index('本轮先执行');b=s.index('\n## 配置与可见性',a)
s=s[:a]+'''本轮求解调参候选完成四类各 3 次独立启动，但出现负净距，已回退求解与提交改动。当前保留跟踪与正常 L 墙修改；回退后另做三轮移动复验及固定视角反复遮挡 shadow。部分遮挡捕获仍有 1.9 s 延迟，未封板。详见[最新报告](../04_实验报告与记录/07_墙体场景/scene1_wall_completion_20261126/REPORT.md)。
''' +s[b:]
s += '\n诊断批次可用 `--continue-after-failure` 保留失败并继续其余纯仿真；这不表示验收通过。需要中止批次时，在输出目录创建 `STOP_AFTER_TRIAL`，工具会在当前轮完成并清理后退出。`--resume` 仅在已有轮次控制源码哈希一致时跳过已完成数据。\n';p.write_text(s)
p=root/'docs/06_场景验证/README.md';s=p.read_text().replace('动态目标与真实墙角的后续独立重复已记录在[墙体动态报告](../04_实验报告与记录/07_墙体场景/scene1_wall_dynamic_20261126/REPORT.md)，仍保留未封板项。', '最新[求解候选与 L 墙复验](../04_实验报告与记录/07_墙体场景/scene1_wall_completion_20261126/REPORT.md)出现负净距，求解调参已回退，仍未封板。');p.write_text(s)
