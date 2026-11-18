# SA-SRM-MPC 七张展示图

制作日期：2026-11-03。对应用户截图中的七类图。统一中文、白底、16:9；每图提供 **3840×2160 PNG（240 dpi）** 和 **SVG 矢量图**。PNG 可直接插入演示文稿，SVG 适合进一步编辑和放大排版。

图1、2、6、7从已经验收的真实仿真/测量/耗时记录重绘；图3、4、5调用项目原有数学函数绘制。没有用截图的示意缩略图代替实验结果，没有重跑优化、调整算法参数或改写 Stage 1–5 核心代码。

## 图表与建议图注

| 图 | 图片 | 建议图注与展示重点 |
|---|---|---|
| 1 普通 MPC | [高清 PNG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/01_goal_oriented_mpc.png) · [SVG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/01_goal_oriented_mpc.svg) | **普通 Goal-Oriented MPC 的滚动优化轨迹。** 实线为实际运动，虚线为 t=1、3、5 s 当时的20步预测，箭头表示对应航向。本场景在7.2 s满足位置和速度到达条件，末位置误差0.0406 m、末速度0.0413 m/s。预测与实际轨迹部分重合属于真实结果。 |
| 2 KF 预测 | [高清 PNG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/02_kalman_prediction.png) · [SVG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/02_kalman_prediction.svg) | **位置观测下的 Kalman Filter 状态估计与未来位置预测。** 左侧展示真值、带噪观测、KF估计；右侧为t=10 s的未来2 s预测，含95%二维Gaussian位置区域。观测/KF位置RMSE分别0.2155/0.0546 m，速度RMSE约0.0191 m/s，沿用原3 s预热口径。 |
| 3 Random Loss | [高清 PNG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/03_random_loss.png) · [SVG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/03_random_loss.svg) | **表面间距与径向接近速度对规划损失的影响。** 调用原Random Loss，绘制c=0、0.5、1、2 m/s曲线；相同速度下距离增大损失下降，相同距离下接近速度增加损失上升。横轴d为表面间距，中心距离为d+r_R+r_O。 |
| 4 Adaptive θ | [高清 PNG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/04_adaptive_theta.png) · [SVG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/04_adaptive_theta.svg) | **风险偏好随预测不确定性线性增长并饱和。** 使用任务书原参数θ_min=0、θ_max=5、σ_ref=0.5 m；σ=0.2 m时θ=2，σ≥0.5 m时θ=5。该图验证映射计算，不能用来宣称自适应控制优于固定θ。 |
| 5 Spectral Risk | [高清 PNG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/05_spectral_risk.png) · [SVG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/05_spectral_risk.svg) | **θ提高高损失分位数的谱权重。** 左侧为M=64的离散谱权重；右侧单独使用任务书四损失例子[0,0.1,0.3,1.0]，其SRM由θ=0的0.350变为θ=5的0.786。M=64最后25%分位数的累计权重由25.0%变为71.8%。谱权重不是样本真实发生概率。 |
| 6 完整动态避障 | [高清 PNG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/06_sa_srm_mpc_navigation.png) · [SVG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/06_sa_srm_mpc_navigation.svg) | **KF、SRM与约束MPC集成后的横穿场景闭环结果。** 左侧为机器人/障碍物实际轨迹，圆形表示各时刻实体半径；右侧展示t=3 s的机器人预测计划、障碍物预测均值与90%位置区域。本实例7.3 s到达目标，最小实际表面间距0.1685 m，无实际碰撞。 |
| 7 耗时与稳定性 | [高清 PNG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/07_solver_time_stability.png) · [SVG](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/07_solver_time_stability.svg) | **Stage 5五次已验收运行的逐周期历史求解时间。** 五段曲线按运行顺序拼接，共487周期；合并均值33.56 ms、P95为88.94 ms、最大139.52 ms，11周期超过100 ms。红叉是8次求解失败，菱形是1次成功解被保护拒绝，共9次回退。 |

## 解释时需要保持的边界

- 图2的95%区域来自二维χ²分位数，采用半轴√(χ²_(2,0.95) λ_i)。不是用一维1.96σ冒充二维区域。本例协方差各向同性，所以局部区域呈圆形，这是实际结果。
- 图6使用原控制配置δ=0.1，对应90%位置区域，未将其改成95%来绘图；位置区域不包含障碍物物理半径，不等同于完整碰撞安全裕量。橙色实体圆和绿色预测位置区域是不同对象。
- 图6只展示单障碍物横穿实例，未展示的同向场景仍存在绕圈问题；本轮没有解决或隐藏为新验收结论。完整局限和两组机制对照见 [最终验收报告](/home/changes/科研/SA_SRM_MPC/docs/03_项目验收与性能/FINAL_ACCEPTANCE_REPORT.md)。
- 图7用原记录重新绘图，没有重新测量硬件性能；求解计时含上下文准备、SLSQP及解检查，不含文件输出和绘图。合并P95不同于各场景P95的最大值。超过100 ms的11个周期意味着不能宣称硬实时。
- 图3–5是公式机制图，不能当成算法优越性的闭环证据。已有最小闭环对照尚未证明自适应θ相对固定θ的性能优势。

## 数据来源与复现

- 图1：`/home/changes/科研/SA_SRM_MPC/results/stage1_validated/default/`。
- 图2：`/home/changes/科研/SA_SRM_MPC/results/stage2_validated/default/`。
- 图3–5：`/home/changes/科研/SA_SRM_MPC/risk/` 原函数与Stage 3保存的参数/四损失样例。
- 图6：`/home/changes/科研/SA_SRM_MPC/results/final_acceptance_20261102/comparisons/crossing/full/`。
- 图7：`/home/changes/科研/SA_SRM_MPC/results/stage5_validation/`的5次运行记录。
- [figure_metadata.json](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/figure_metadata.json)：输入与脚本SHA-256、具体时刻、置信水平和数值校核结果。
- [data目录](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/data)：绘图数值CSV。
- [00_preview.png](/home/changes/科研/SA_SRM_MPC/results/presentation_figures_20261103/00_preview.png)：七图总览。

在原项目中复现到新目录：

```bash
cd /home/changes/科研/SA_SRM_MPC
MPLCONFIGDIR=/tmp/sa_srm_mpc_matplotlib python3 tools/make_presentation_figures.py \
  --output results/presentation_figures_replay
```

仅当需要重新生成本工具已输出的七图时添加`--overwrite`。该选项不修改算法输入或旧仿真结果。中文字体使用系统Noto CJK；SVG将文字转成矢量路径，避免换电脑后缺字。
