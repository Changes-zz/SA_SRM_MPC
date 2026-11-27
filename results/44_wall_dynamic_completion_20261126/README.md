# 本轮结果入口

**未封板。求解调参候选已从运行代码回退。** 详见 [REPORT.md](REPORT.md)。

| 目录 / 文件 | 内容 |
|---|---|
| `final/` | 同一求解候选的四场景各 3 轮诊断；名称不代表验收通过 |
| `impaired/` | 修复 QoS 后的四场景轻度扰动，各 1 轮 |
| `restored/` | 回退求解调参后，保留跟踪/正常 L 墙的三轮移动复验 |
| `restored_occlusion_shadow/` | 固定视角反复遮挡，无驱动，区分初见与真正重现 |
| `shadow_01/`、`impaired_shadow/` | 无扰动兼容性与扰动链路预检 |
| `probe/`、`ftol_1e4_attempt/`、`refined_probe/`、`eliminated_probe/`、`reachable_probe/` | 独立探索和失败记录，不拼入 12 轮 |
| `impaired_qos_failure/` | QoS 不兼容导致扫描未送达的排除数据 |
| `snapshots/candidate/` | 被测候选完整控制源码及工具；非当前启用版本 |
| `snapshots/restored/` | 回退后实际复验的控制源码 |
| `snapshots/noise_transport/` | 噪声组实际使用的可靠 QoS relay |
| `assessment.json`、`occlusion_shadow_assessment.json` | 门槛、时序与核销审计 |
| `validation.json`、`rollback.json` | 测试、版本与回退校验 |
| `reporting/` | 报告、校验和一次性文档迁移脚本 |
| `ITERATIONS.md`、`DIRECTORY_MOVES.json` | 修改过程与目录移动记录 |

在仓库根目录重算现有数据的报告：

```bash
python3 sa_srm_mpc_ros/tools/assess_wall_suite.py results/44_wall_dynamic_completion_20261126
python3 results/44_wall_dynamic_completion_20261126/reporting/generate_report.py
python3 results/44_wall_dynamic_completion_20261126/reporting/validate_artifacts.py
```

`update_docs.py` 是本轮一次性文档迁移记录，不要重复执行。复现实验使用新输出目录，保留本轮原始文件；当前运行脚本消费的是回退后的版本。要复现失败候选，应显式使用快照目录内的工具与源码，而不是覆盖当前工作区。候选快照使用本机相同 ROS overlay 和提取器库。

轻度扰动的实际 relay 在 QoS 修复后与初始快照不同。复现扰动时，应在独立的候选快照副本中覆盖 `snapshots/noise_transport/` 的对应文件；初始未修复版本另存于 `snapshots/noise_before_qosfix/`。各版本哈希均保留。
