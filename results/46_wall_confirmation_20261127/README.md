# 46：全时域余量与两帧确认的最终收敛（2026-11-27）

[报告](REPORT.md) · [预设验收口径](CRITERIA.md) · [发布判定](release.json)

| 路径 | 内容 |
|---|---|
| `comparison/min5/`、`comparison/min4/` | 两帧确认版本的固定视角重复遮挡与 0.01 m 噪声 shadow 对照 |
| `shadow_configs/`、`selection.json` | 对照配置与选型理由；最终选 4 点（五点上限二次恢复超时） |
| `final/` | 四场景各 3 轮无噪声独立启动 |
| `impaired/` | 四场景各 1 轮，0.01 m 测距噪声 + 50 ms 仿真时间延迟 |
| `assessment.json` | 硬门槛、完整感知诊断、tentative 删除计数及停车/运动期采纳率 |
| `solver_restoration.json` | results/43 solver 完整还原哈希 |
| `exploration/min5_recovery_failure/` | 未通过恢复门槛的五点 12+1 轮与旧快照，完整保留 |
| `snapshot_final/` | 105 个冻结源码/资源文件；仿真版本，不覆盖写入 |
| `real_sync.json` | 仅通过全部硬门槛后生成的真机配置同步记录 |
| `pytest.xml`、`tests.log` | 性能实验停止后运行的完整回归 |
| `reporting/` | 本轮报告、选型、检查与发布脚本 |

采纳率为诊断项，按 request.state 中的 |v|<0.05 m/s 拆分停车等待与运动。最终是否仿真封板以 release.json 与报告为准；真实硬件 dry-run 另需真实输入和标定。
