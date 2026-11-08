# Stage 4 集成验收报告

日期：2026-10-31（Asia/Shanghai）。

Stage 4 正式 gate 通过，允许进入 Stage 5。原 Stage 1–3 的全部 434 个文件（含原测试、配置、文档和结果）SHA-256 均未改变。

## 已实现

新增 integration/、integration_config.yaml、integrated_main.py，将位置观测、原 KF 预测、原固定联合采样上下文、SRM、Unicycle rollout、Goal/Control Cost、动态安全约束和 slack 连接成闭环。
没有改写任何 Stage 1–3 文件，没有读取真实未来障碍物轨迹进行控制。
目标函数使用任务书既定 J_goal+J_control+lambda_R*J_risk+lambda_s*sum(s²)，不含 Terminal Cost。
风险批量适配与原 Stage 3 逐样本实现一致，分段梯度和约束 Jacobian 通过中心差分检查。

## 预先声明的验收条件

完整场景均到达、无实际碰撞、执行区间最小表面间距≥0；求解失败/保护回退比例≤5%；约束违反≤1e-6；输入死区后的相邻符号翻转比例≤35%。
这些阈值在首次闭环运行前已经写入配置，未根据试验结果放宽。

## 结果

| 场景 | 仿真时间 s | 末距离 m | 末速度 m/s | 最小真实间距 m | 回退 | 回退比例 | 求解均值 ms | P95 ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| crossing | 7.3 | 0.04205 | 0.03437 | 0.16850 | 2 | 2.74% | 36.48 | 98.40 |
| moving_ahead | 13.3 | 0.03231 | 0.04951 | 0.11843 | 3 | 2.26% | 36.40 | 81.53 |

152 项测试通过。保存数据由原 KF 和原 SRM 接口逐周期重算，风险最大误差约 2.22e-16，目标函数最大误差约 5.68e-14。
核验了样本每周期更新一次、周期内复用，KF 后验/预测协方差、每步控制和速度、含 slack 的几何约束，以及连续执行线段的真实最近间距。

## 发现的问题和限制

- 横穿场景开始两周期 SLSQP 返回 status=8（Positive directional derivative for linesearch），均触发制动。
- 同向场景开始两周期同样 status=8；第 40 周期求解成功但下一步 slack 超限，触发近端保护制动。
- 通过的是预先声明的“失败/保护回退比例≤5%”，不意味着所有求解都成功。
- 早期速度估计不确定性很大，全预测时域出现较大 slack：两场景最大约 1.83 m 和 3.11 m。不能把软约束解释为严格概率安全保证。
- 实际接受计划的首步 slack 最大分别约 0.00314 m 和 0.01344 m，均低于 0.02 m 防护阈值。汇总中的首步 slack 最大值还包含回退计划，可能超过此阈值。
- 角速度曲线有少量局部突变和饱和，已记录符号翻转统计，未额外平滑公式；不声称全局稳定或任意环境无振荡。
- 部分周期超过 100 ms。当前平均耗时较低，但不保证硬实时。
- 真实运动严格匀速、位置噪声匹配、单障碍物开放环境；多障碍物数学接口不等于复杂多障碍物闭环已验收。

实际轨迹补充：前方同向障碍物场景在接近目标时出现一次较大的回转/绕圈后才到达。当前 gate 检查到达、间距、约束、失败比例和输入符号翻转，没有规定路径长度或额外回转上限。因此通过验收不代表路径效率理想，也没有证据证明该回转是必要或最优的；本轮未据此追加调参或开展 Stage 6。

## 文件

- 使用说明：STAGE45_README.md。
- 数值结果：results/stage4_validation/。
- 正式判定：results/stage4_validation/stage4_gate.json。
- 图表/动画：crossing/navigation.png、navigation.gif、risk_and_safety.png。
- 测试：stage45_work/stage4_tests.txt 和 stage4_tests.xml。
- 旧文件与 Stage 4 冻结清单：stage45_work/preservation_manifest.json、stage4_frozen_sources.json。
