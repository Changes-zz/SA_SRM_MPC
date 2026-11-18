# Stage 3：独立 Spectral Risk

已实现任务书第四节的 Random Loss、Prediction Uncertainty、Adaptive θ、Exponential Spectral Function、
离散谱权重与 Monte Carlo SRM。使用说明见 [STAGE3_README.md](../../02_阶段说明与报告/STAGE3_README.md)，验收结果见
[STAGE3_REPORT.md](../../02_阶段说明与报告/STAGE3_REPORT.md)。

入口为 `risk_main.py`，配置为 `risk_config.yaml`。
四维联合状态采样、固定样本/权重上下文和候选风险评价均独立于 MPC。
本轮没有接入优化器，原 MPC 目标函数仍只包含 Goal Cost 和 Control Cost。
