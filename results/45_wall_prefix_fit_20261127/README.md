# 45：前缀硬余量与稀疏圆拟合（2026-11-27）

[正式报告](REPORT.md) · [预设门槛](CRITERIA.md) · [机器评估](assessment.json)

| 目录 / 文件 | 内容 |
|---|---|
| `final/` | 同一冻结版本，四场景各 3 轮无噪声独立闭环 |
| `impaired/` | 四场景各 1 轮，0.01 m 噪声 + 50 ms 延迟 |
| `mixed_shadow/` | 最终配置的无噪声墙体 + 动静圆柱禁驱动快检 |
| `restored_occlusion_shadow/` | 最终配置的固定视角重复真实 L 墙遮挡；名字沿用评估工具，不代表回退版本 |
| `noisy_shadow/` | 最终配置的 0.01 m 测距噪声禁驱动快检 |
| `exploration/fit025_curv010/` | 仅放宽拟合阈值，仍有 1.9 s 延迟 |
| `exploration/fit030_curv008_six_points/` | 另一端拟合阈值，仍有 1.9 s 延迟 |
| `exploration/visibility_*` | 关闭完全可见筛选的隔离对照，未采用 |
| `snapshot_requested/` | 补点数修复之前的请求方案快照 |
| `snapshot_final/` | 补点数修复后的冻结源码、配置、launch 和补丁；正式 12+4 轮使用的版本 |
| `reporting/` | 本轮汇总、复核与报告生成脚本，不能代替运行仿真 |
| `suites.log` / `shadows.log` | 顺序执行记录，失败轮次保留 |
| `diagnostics.json` | 最接近时刻与相邻感知、求解/执行 trace；单位和测量边界见报告 |
| `validation.json` / `pytest.xml` / `tests.log` | 同版本审计与最后回归记录 |

这是实验候选数据，未封板；发生硬门槛失败仍继续隔离仿真只用于完成诊断矩阵，不表示验收通过。旧结果 44 原样保留。
