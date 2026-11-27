# 本轮源码快照

- `initial_fit_and_seed/`：圆拟合与停车初值修复阶段。
- `before_uid_recovery/`：平滑轨迹、时域净距约束后的首批重复，仍采用严格上游 UID 关联。
- `before_duplicate_merge/`：UID 修复后、重复圆合并与执行余量修复前的中间版本。
- `before_execution_reserve/`：原始点圆与 UID 修复后的中间版本，尚无最终执行余量。
- `final_control/`：`assessed/` 与 `mixed_shadow_assessed/` 使用的控制及感知源码，含 UID 唯一关联、重复圆合并和执行区间位移余量。
- `evaluation/`：本轮离线评估源码，含其本地 Python 依赖。
- `geometry_triangular.py`：早期压力测试位置函数。

每轮实际文件 SHA256 以各试验目录的 `source_sha256.json`、`trial.json` 为准。快照不包含 ROS/Gazebo 系统依赖；构建说明见主仓库场景指南。
