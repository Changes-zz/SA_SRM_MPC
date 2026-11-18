# Stage 1：普通 Goal-Oriented MPC

> 文档入口：[文档总目录](docs/README.md) · [R1 报告与实验索引](docs/R1_INDEX.md)。本 README 下文保留 Stage 1 阶段的历史描述；项目当前状态请查阅索引中的最新报告。

Stage 3 的独立风险模块已完成，见 [Stage 3 使用说明](docs/02_阶段说明与报告/STAGE3_README.md) 和 [验收报告](docs/02_阶段说明与报告/STAGE3_REPORT.md)。
当前尚未将风险接入 MPC，Stage 4 未开发。

本文件保留 Stage 1 的运行与设计说明。Stage 2 已作为独立预测模块完成，见
[Stage 2 使用说明](docs/02_阶段说明与报告/STAGE2_README.md) 和 [Stage 2 验收报告](docs/02_阶段说明与报告/STAGE2_REPORT.md)。
Stage 1 控制器、配置及原测试保持不变；下述“本轮”指 Stage 1 开发记录。

实现依据为[算法实现任务书](docs/01_任务书与总体设计/SA_SRM_MPC_算法实现任务书.md)第 5.2、5.4、5.5、5.9 和第七节 Stage 1。
本轮范围为无障碍物、无噪声、无参考路径的闭环导航。未实现 Stage 2–5。

## 运行

Python 3.10 或以上。当前环境已经安装运行依赖；新环境可执行：

```bash
cd /home/changes/科研/SA_SRM_MPC
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
```

运行默认场景，导出静态图、GIF 动画和可独立打开的 HTML 回放：

```bash
python3 main.py --animate
```

输出默认使用上海时区时间戳目录。已有非空输出目录会被拒绝覆盖。
`results/stage1_validated/default/replay.html` 包含播放、暂停、逐帧和倍速控制；GIF 可直接预览。
回放包含完整运动轨迹、当前朝向、目标及容差圆、当前周期 MPC 预测轨迹，以及同步的输入/误差/速度/求解时间曲线。
图中时刻 k 对应状态 ξ_k；预测从 ξ_k 开始，末帧保留最后一次求解的预测。
输入曲线使用执行区间起点的时间，状态曲线使用状态时间。

有桌面 GUI 时可观察真实闭环计算中的更新：

```bash
MPLBACKEND=TkAgg python3 main.py --live
python3 main.py --initial-state 0 0 3.141592653589793 0 --goal 5 0 --animate
```

`--live` 需要可用的 GUI 后端；无显示器的本环境采用离线动画验收。
仿真用固定 Δt 推进，在线窗口尽量按 Δt 刷新；求解超时不会改变动力学步长。

## 测试与复现

```bash
python3 -m pytest -q
python3 main.py --suite --animate --output results/my_stage1_run
python3 tools/verify_results.py results/my_stage1_run
```

`--suite` 包含默认/朝北/朝南/精确背向目标/已有背向速度/目标点仍在运动/偏移起点/已到达八个场景。
若任一场景未到达、发生求解失败或违反约束，主程序保存诊断数据后返回非零退出码。
完整测试记录位于 `results/stage1_validated/test_results.xml` 和 `test_output.txt`。
验收汇总见 `results/stage1_validated/acceptance.md`，开发说明见 [Stage 1 报告](docs/02_阶段说明与报告/STAGE1_REPORT.md)。

## 模块组织

```text
main.py                    CLI / 场景入口
config.yaml                全部算法及初始试验参数
settings.py                配置读取与校验
environment/robot.py        机器人状态与单步执行
environment/simulation.py   仅执行首输入的闭环、到达判定及日志
mpc/robot_dynamics.py       原式 Euler Unicycle Model / rollout / 速度向量
mpc/mpc_objective.py        Goal Cost + Control Cost
mpc/constraints.py          输入边界、预测速度线性约束、初猜可行化
mpc/mpc_solver.py           SLSQP、Warm Start、停滞重试、失败制动
visualization/plots.py      实时窗口、静态图、GIF 和 HTML 回放
prediction/  risk/         仅 README 预留，未提前实现后续阶段
tests/                     运动模型、数学代价、求解、闭环及保存数据测试
tools/verify_results.py     独立检查保存的轨迹与数值结果
results/                   仿真、参数、版本、测试记录
```

动力学、代价、约束、求解器和仿真相互分离。`MPCSolver.solve(robot_state, goal, previous_control)`
返回控制序列、预测状态和求解诊断。后续可扩展求解接口传入障碍物预测和固定采样；不需要改写运动模型或现有 Goal/Control Cost。

## 数学对应与实施选择

状态为 `[x,y,ψ,v]`，输入为 `[a,ω]`。严格采用任务书的显式 Euler 更新；不在模型内部截断速度或归一化航向。
`rollout` 返回 `(N+1,4)`，第 0 行为当前状态。Goal Cost 对第 1 至 N 行位置误差求平方和并乘 q_g。
Control Cost 为 `Σ(uᵀRu + ΔuᵀDΔu)`；R、D 在初版取非负对角阵。
首个 Δu 相对于上一周期实际执行输入计算，包括失败回退输入。
没有额外的 Terminal Cost、目标速度代价、风险代价或末端约束。

任务书给定：Δt=0.1 s、N=20、v∈[0,1] m/s、a∈[-1,1] m/s²、ω∈[-1.5,1.5] rad/s。
Monte Carlo 64 属于后续阶段，本轮不启用采样。

任务书未给定而本轮采用的初始试验值均集中在 `config.yaml`：

- q_g=1；R=diag(0.1,0.001)，D=diag(0.2,0.002)。对加速度保留平滑惩罚，较小的转向权重避免近目标转向收益被代价淹没。初版 R、D 各自两通道同量级导致近目标停滞，详见报告。
- 到达要求同时满足距离≤0.1 m、|v|≤0.05 m/s；不限制最终朝向。最大 400 步，防止无限仿真。
- SLSQP 使用有限差分、最多 100 次迭代、ftol=1e-6；解还必须成功、目标值有限且最大约束违反≤1e-7。
- Warm Start 左移上一周期的完整控制序列，末输入重复一次，再修复与当前速度不相容的初猜。
- 冷启动按目标方位生成有界转向初猜；角误差≤1.2 rad 后允许加速，期望速度用简单制动距离估计。它只用于初始化，执行输入仍由 SLSQP 决定。
- 若未到达且当前速度<0.05 m/s、上一计划首加速度绝对值<1e-4 m/s²，则丢弃停滞 Warm Start 重试冷初猜。未添加路径跟踪或新代价。
- 对接受解仅修复≤1e-7 的浮点约束残差；原始最大违反量和修复后的最大违反量均记录。动力学本身始终使用原式。
- 求解失败/非有限结果/不可行结果触发最大可行减速、ω=0，记录原因并清除 Warm Start。下一周期使用实际回退输入计算 Δu；初始状态本身非法时直接拒绝运行。

## 输出约定

每场景包含：

- `trajectory.npz`：`states(T+1,4)`、`controls(T,2)`、`predictions(T,N+1,4)`、goal、dt。
- `states.csv`：时间、状态、目标距离；`controls_solver.csv`：控制及逐周期诊断（零步场景无控制 CSV）。
- `solver_records.json`：求解状态、失败信息、已执行计划目标值及两项分量、初猜目标值、耗时、迭代数、约束残差、Warm Start/冷重试标志。无穷诊断残差在 JSON 中写为 null，CSV 保留文本。
- `summary.json`：到达结果、误差、末速度、路径长度、失败数、耗时统计及超周期次数。
- `config_snapshot.json`、`provenance.json`：完整实际配置、依赖版本与运行代码 SHA-256。
- `overview.png`：轨迹及数值曲线。默认场景可另含 `motion.gif`、`replay.html`。

到达判定后仿真结束，不强行把末速度置零；末速度应低于已配置的到达阈值。
非凸有限时域 MPC 不保证任意初值的全局收敛，也不保证硬实时；八个开放环境场景用于本轮功能验收。
