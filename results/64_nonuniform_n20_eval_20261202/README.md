# 阶段三：N=20 非均匀时间网格隔离验证

目录名沿用用户方案 `64_nonuniform_n20_eval_20261202`，实际实施与仿真日期为 2026-12-03。仅实施阶段三，不合入主线、不开展阶段四、不录制视频。

**结果：12/12安全到达、全部RTF≥0.99、采纳率100%、所有worker P95<85ms；两种非均匀方案均未通过全部阶段三目标。** 3.2s更适合作为后续优化起点：crossing/mixed圆柱净距较同批2s分别提高25.1%/17.5%，occlusion到达24.28s，dual P95=78.8ms，但dual原始SLSQP收敛率仅86.8%（目标≥99%）。3.4s的dual收敛率为78.4%，occlusion为26.141s，略超预先声明的26s上限。主线不合入。

本批已完成 12/12 轮；安全到达 12/12。全部结果与原始失败均保留。

## 三档设计与不变项

uniform_2.0s：20×0.10 s；nu_8x010_12x020：8×0.10+12×0.20 s，T=3.2s；nu_6x010_14x020：6×0.10+14×0.20 s，T=3.4s。N=20、在线40个控制决策量。前3步恒为0.10s，执行前缀0.30s、命令周期50ms、租约100ms。速度上限0.28m/s、q_acc=0.40m/s²，RTF=1。

沿用58当前主线的Supervisor/预测截止保护：请求solve_budget=0.15s，prediction_solve_budget保留85ms上限并扣除100ms租约与20ms调度；worker继续扣除排队时间，ShadowEngine的0.9预算系数保持，escape默认85ms、static默认120ms。观测有效期0.30s。未沿用62/63为慢速或粗步实验添加的RTF预算放宽及调度储备特例。因此与63是历史参考对比，而同批uniform行是主要对照。

雷达KF和基准CV过程噪声仍为A(0.10)、Q(0.10,q_acc)。远端0.20s用两个原有0.10s子步，机器人状态与障碍后验先按原有规则对齐，再取非均匀节点。相同物理时刻的均值/协方差误差<1e-12；不假设所有后验/时域的粗步膨胀恰好都是26%。风险采样、损失、theta、谱权重、目标函数、KS、机会约束和惩罚权重不变。J_control不乘h；h仅用于动力学和从状态差分复算控制。

热启动在旧控制时间中点上对t_mid+0.10s插值，动态slack同索引插值，再进行逐节点h投影；均匀网格走原old[k+1]精确分支。静态可达半径、终点初值和4s恢复包络按物理累计时间处理。原近端保留计划复检仍用0.10s。

## 逐轮结果

|配置|场景|到达/s|圆柱/墙净距/m|P95/ms|采纳率|SLSQP收敛|RTF|未过运行门槛|
|---|---|---:|---:|---:|---:|---:|---:|---|
|nu_6x010_14x020|crossing|31.30|0.517/0.900|78.2|100.00%|88.93%|0.9994|通过|
|nu_6x010_14x020|dual|54.29|0.407/1.214|79.1|100.00%|78.42%|0.9994|通过|
|nu_6x010_14x020|mixed|25.29|0.570/1.481|74.8|100.00%|96.77%|0.9994|通过|
|nu_6x010_14x020|occlusion|26.14|1.754/1.682|61.4|100.00%|96.46%|0.9994|通过|
|nu_8x010_12x020|crossing|25.61|0.543/1.490|63.1|100.00%|98.63%|0.9995|通过|
|nu_8x010_12x020|dual|54.31|0.497/0.576|78.8|100.00%|86.79%|0.9994|通过|
|nu_8x010_12x020|mixed|25.46|0.514/1.461|66.3|100.00%|97.75%|0.9995|通过|
|nu_8x010_12x020|occlusion|24.28|1.751/1.682|63.9|100.00%|96.60%|0.9994|通过|
|uniform_2.0s|crossing|25.19|0.434/1.502|53.0|100.00%|100.00%|0.9995|通过|
|uniform_2.0s|dual|49.78|0.416/1.351|62.3|100.00%|96.60%|0.9995|通过|
|uniform_2.0s|mixed|25.88|0.438/1.448|55.8|100.00%|99.55%|0.9993|通过|
|uniform_2.0s|occlusion|23.09|1.748/1.684|44.2|100.00%|99.48%|0.9993|通过|
## 预先声明的验收与结论

安全到达：真值终点误差≤0.10m、圆柱和墙体表面净距均≥0.02m。实时运行：RTF≥0.99、worker P95<85ms、采纳率≥99%。阶段三目标：occlusion到达≤26s；dual P95<85ms且SLSQP成功率≥99%；crossing/mixed相对同批uniform圆柱净距同时增加≥0.05m和≥10%。后两项是预先声明的工程幅度门槛，不是统计显著性检验。

- uniform_2.0s：完成4/4，安全4/4，运行门槛全部通过=True，阶段三全部目标通过=False；分项目标={'occlusion_arrival_26s': True, 'dual_p95_85ms_and_slsqp99': False, 'crossing_clearance_gain': False, 'mixed_clearance_gain': False}。

- nu_8x010_12x020：完成4/4，安全4/4，运行门槛全部通过=True，阶段三全部目标通过=False；分项目标={'occlusion_arrival_26s': True, 'dual_p95_85ms_and_slsqp99': False, 'crossing_clearance_gain': True, 'mixed_clearance_gain': True}。

- nu_6x010_14x020：完成4/4，安全4/4，运行门槛全部通过=True，阶段三全部目标通过=False；分项目标={'occlusion_arrival_26s': False, 'dual_p95_85ms_and_slsqp99': False, 'crossing_clearance_gain': True, 'mixed_clearance_gain': True}。

此外，summary.csv/json单独列出58号同场景正常3轮的历史最低圆柱/墙净距及reference58_clearance_passed。3.2s的dual墙距约0.576m，略低于58历史最低约0.578m，因此也不能宣称完全满足原先的不弱于58净距标准。uniform只是对照，不要求其相对自身产生净距增益。

每档每场景仅1轮，ROS调度和随机采样次数随轨迹变化；不能据此宣称普遍最优或拆分单独因果。终点阶段从首次进入0.6m范围到goal事件，包含离开范围再返回；terminal_yaw_rotation_rad累计该阶段绝对转角，不能把它直接当作完整圆圈数。

## 与63号的直接对比

`summary.csv/json` 每个新结果均包含同场景63号dt=0.10/0.15/0.20的到达、圆柱/墙净距、P95、采纳率和SLSQP成功率参考列。63号旧CSV/JSON/原始数据未修改。主比较以同批uniform基线为准。

## 可复核交付

`gates.log`、`pytest.log`：67项硬门槛与579项完整回归；`mathematical_validation.json`量化最大梯度误差约1.26e-6，均匀退化及CV等价实测误差为0；早期遥测兼容/测试启动问题保存在旧failure日志，均发生于Gazebo前。`cost_recomputation.json`：逐result五项代价恒等式、非均匀h控制差分及CV末端复算。`screening_metrics.png`、`trajectories.png`：静态汇总图。

`protected_sha256.json`、`source_audit.json`、`experimental_diff.patch`：主工作区原状与隔离差分；`frozen_source_sha256.json`及每轮source_sha256：实验冻结源码。`verification.json`：40维、三步0.30s、租约与日志完整性。`nominal/`保留12轮controller.jsonl、recording.jsonl、配置、summary及outcome。

运行 `./reproduce.sh` 重建汇总与审计；`./reproduce.sh --run-new /绝对路径/全新空目录` 在全部测试通过后执行新12轮，不覆盖任何旧尝试。源代码已冻结在experiment_src中；无需改主线或安装新的运行包。历史HUD/视频不变；本批无GUI，不扩展主线HUD的非均匀时域显示。

