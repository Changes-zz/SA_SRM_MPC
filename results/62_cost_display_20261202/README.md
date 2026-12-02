# RViz 分项cost显示与字号调整（2026-12-02）

原有`SRM sum`文字替换为`MPC costs`多行显示：Goal、Control、Risk (weighted)、Slack、TOTAL。最终字号高0.24m，比初始0.18m增大约33%；文字中心在小车世界坐标+x方向偏移1.7m、z=2m。

| 显示 | 数值来源 |
|---|---|
| Goal | 最终计划的goal_cost，已含目标权重 |
| Control | 最终计划的control_cost，含输入与控制变化惩罚的R、D权重 |
| Risk (weighted) | risk.weight × risk_cost，直接显示进入总目标的加权值 |
| Slack | 最终动态和静态松弛惩罚之和，已含松弛权重 |
| TOTAL | 原目标函数objective，等于以上四项之和 |

使用求解器最终候选（包含修复或兜底后的结果）中已有的求值，不额外滚动仿真或重采样风险。主配置、代价公式、权重、求解器和安全约束未改。纯Stage1场景的Risk、Slack为0。

沿用`/sa_srm_mpc/risk_marker`话题及`mpc_risk/0`标记ID，旧RViz会直接更新文字；新RViz配置中显示名为`MPC cost breakdown`。只在新计划被采纳时更新，0.4秒无更新过期，缺失/非有限/不一致数值删除旧标记。日志result新增costs字典，原始risk_cost字段保留其未加权语义。

## 验证

- `pytest.log`：548项完整回归通过，2条既有SLSQP边界裁剪警告；新增覆盖worker传递、旧标记替换、加权与总和以及坏数据清除。字号由0.18调至0.24后另做实际RViz核验。
- `smoke/`：初始0.18m显示的crossing完整冒烟录像及日志；`font_smoke/`为最终0.24m字号，同样录到到达目标。
- `font_marker_receipts.jsonl`：独立只读观察器收到的250条实际Marker；`display_audit.json`验证全部与已采纳计划cost文本一致，四项之和等于总cost，字号0.24m，旧SRM sum消失。
- `verify_display.py`可重新核对真实发布内容与控制日志。这里验证显示和信息传递，不是新增算法性能统计。

![最终字号预览](cost_display_preview.png)

重启原来的场景脚本即可加载。当前为源码可编辑安装，无需重新编译；其他机器使用非可编辑安装时按原构建方式更新包。
