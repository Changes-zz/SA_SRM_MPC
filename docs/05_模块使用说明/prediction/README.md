# Stage 2：Dynamic Obstacle Prediction

本模块已独立实现任务书 Module 1。运行方法、时间约定、噪声选择与输出说明见
[Stage 2 使用说明](../../02_阶段说明与报告/STAGE2_README.md)。开发结果见 [Stage 2 验收报告](../../02_阶段说明与报告/STAGE2_REPORT.md)。

`KalmanFilter.predict()` 只执行一步时间预测，`KalmanFilter.update(measurement)` 只执行观测修正。
`ObstaclePredictor.update(measurement)` 为等间隔观测封装完整更新：首次修正 t=0 先验，其后先预测再修正。
`ObstaclePredictor.predict_horizon(horizon)` 返回 τ=1…N 的四维联合 Gaussian 预测，并保持当前后验不变。

预测实验入口为 `prediction_main.py`。本模块没有接入 MPC 的目标函数，未实现风险评价或后续阶段。
