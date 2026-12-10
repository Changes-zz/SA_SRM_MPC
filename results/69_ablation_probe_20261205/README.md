# 69：小规模配对消融探针（32轮已完成）

本实验以67号冻结 manifest 为输入，选择 crossing/03、dual/02、dual/06、mixed/08 四个近距离或异常种子；每个种子 nominal/impaired × adaptive/θ=0/θ=5/λ_R=0，共32单元。选择偏向已知困难轮次，不代表场景总体。λ_R=0 不关闭机会约束；θ=0 为均匀经验损失权重，θ=5 为固定谱风险。其余参数沿用58/67基线，原公式及67冻结源不改。67 nominal 原始结果另保留，本探针四组均重新运行，按同一 manifest 输入配对，不能假定闭环调度逐位相同。`probe_manifest.json` 为输入清单，四套配置和该清单的哈希见 `frozen_inputs_sha256.json`。

运行以原67 runner串行启动独立ROS/Gazebo实例，每轮保留日志和结果、不选择性重跑；所有完成收据写入 `trial_execution.jsonl`。`analyze_probe.py` 只输出已完成单元和确实存在的配对差值；后验风险是固定真值公式，和在线谱风险目标不同。失败或不安全轮次保留；到达时间只在到达时有值，固定90秒惩罚是另一个描述指标。样本小且挑选困难输入，不做显著性结论。

首次启动在产生仿真进程前发现配置复制时跟随了符号链接，导入路径检查正确阻止运行；其不完整目录保存在 `preflight_failed_import_check/`。配置改为保留原链接后才启动首轮；不是试验后挑选重跑。需要有本地ROS/Gazebo回环套接字权限和可用环境。已完成记录不可覆盖；中断的无收据目录须保留并人工归档后才能继续该单元，并报告这次中断。

继续未完成单元：先验证 `frozen_inputs_sha256.json`，然后加载 `/opt/ros/humble/setup.bash`、`/home/changes/perception_ws/install/setup.bash` 和仓库 `runtime_ros/install/setup.bash`，设置 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1`，运行 `python3 run_probe.py`。当前源、主线、67 manifest 由67的 verify在每轮前后检查。`python3 check_configuration.py` 检查风险开关和固定随机样本；`python3 analyze_probe.py` 可随时刷新结果。运行中请勿并行启动会显著占用CPU的求解实验。
