"""Summarize this recording batch honestly, including the horizon comparison."""
from pathlib import Path
import hashlib
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
entries = json.loads((OUT/'videos_manifest.json').read_text())
for e in entries:
    group = 'formal' if e['name'].startswith('formal') else f'comparison_{e["parameters"]["horizon"]}'
    trial = OUT/group/e['parameters']['scenario']
    rows = [json.loads(x) for x in (trial/'recording.jsonl').read_text().splitlines()]
    odom = [r for r in rows if r['type'] == 'odom']
    xy = np.array([r['position'] for r in odom])
    e['x_range_m'] = [float(xy[:,0].min()),float(xy[:,0].max())]
    e['safe_model_audit'] = (e['goal_reached'] and min(e['dynamic_gap_estimate_m'].values()) >= .02
                            and e['minimum_wall_gap_estimate_m'] >= .02)
protected = json.loads((OUT/'protected_sha256.json').read_text())
changed = [name for name, digest in protected.items()
           if hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != digest]
receipt = dict(trials=entries, protected_files=len(protected), changed_protected=changed,
               independent_trials=6, formal_trials=4,
               safe_trials=sum(e['safe_model_audit'] for e in entries))
(OUT/'recording_audit.json').write_text(json.dumps(receipt,indent=2)+'\n')
assert not changed and receipt['safe_trials'] == 6

fig,(ax,vel) = plt.subplots(1,2,figsize=(12,6),layout='constrained')
grid = np.loadtxt(ROOT/'sa_srm_mpc_gazebo/maps/scene1.txt',dtype=int)
height,width = grid.shape
for r,c in np.argwhere(grid==1):
    ax.add_patch(Rectangle((c-width/2,height/2-r-1),1,1,facecolor='#b6bcc1',edgecolor='white',lw=.4))
for steps,color in [(20,'#2274b9'),(30,'#d16523')]:
    trial = OUT/f'comparison_{steps}'/'crossing'
    rows = [json.loads(x) for x in (trial/'recording.jsonl').read_text().splitlines()]
    odom = [r for r in rows if r['type']=='odom']
    xy = np.array([r['position'] for r in odom]); ts=np.array([r['stamp'] for r in odom])
    speed=np.array([np.linalg.norm(r['velocity']) for r in odom])
    ax.plot(xy[:,0],xy[:,1],color=color,lw=2,label=f'T={steps/10:.1f}s')
    vel.plot(ts,speed,color=color,lw=1.4,label=f'T={steps/10:.1f}s')
ax.scatter([0],[4],marker='*',s=120,c='green',label='Goal',zorder=5)
ax.scatter([0],[-1],s=40,c='black',label='Start',zorder=5)
ax.set(xlim=(-2.2,2.2),ylim=(-1.5,5),xlabel='World x (m)',ylabel='World y (m)',title='Recorded ego trajectories')
ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(fontsize=9)
vel.set(xlabel='Simulation time (s)',ylabel='Measured ego speed (m/s)',title='Recorded speed (cap = 0.40 m/s)')
vel.axhline(.4,c='gray',ls='--',lw=1);vel.grid(alpha=.2);vel.legend()
fig.suptitle('Crossing | Same controller and noise model | One run per horizon')
fig.savefig(OUT/'crossing_horizon_comparison.png',dpi=160)
plt.close(fig)

lines = ['# RViz 汇报视频重录（2026-12-01）','',
'已重新录制 **4 段正式场景 + 2 段时域对照**，另提供一段左右并排对照。全部使用当前58版算法，正常扫描、固定相同场景与初始状态；本轮6/6到达且事后模型净距≥0.02m。旧录像保持原样。','',
'## 视频入口','',
'正式场景均为 **T=2.0s、速度上限0.28m/s**；对照仅为crossing，速度上限0.40m/s，T分别为2.0s/3.0s。两者都保持雷达过程加速度标准差0.40m/s²和全部目标/风险权重。','',
'| 视频 | 时长/s | 到达仿真时刻/s | 最小圆柱净距/m | 最小墙净距/m | 规划接受率 |',
'|---|---:|---:|---:|---:|---:|']
for e in entries:
    lines.append(f'| [{e["name"]}]({e["video"]}) | {float(e["media"]["format"]["duration"]):.2f} | '
                 f'{e["goal_stamp"]:.2f} | {min(e["dynamic_gap_estimate_m"].values()):.3f} | '
                 f'{e["minimum_wall_gap_estimate_m"]:.3f} | {e["acceptance_fraction"]:.2%} |')
lines += ['', '[左右并排播放：左2秒、右3秒](videos/crossing_T2s_vs_T3s_v0.40.mp4)。独立录像按录制起点并排，取共同长度30.55秒；没有时间缩放，不能视为逐帧严格同步的消融实验。', '',
'## 本次实录的结论边界','',
'四个正式录像均无规划拒收。0.40m/s的2秒对照有2次拒收（见原始summary.json）；3秒对照无拒收，均安全到达。当前4段正式录像是4轮新记录，不能写成本次重新完成16轮；16/16、542项测试是[58版历史验收](../58_fragmented_lidar_geometry_20261129/README.md)的结果。','',
'**本次3秒版本仍有向世界坐标负x侧绕行，没有复现截图所说的“3秒一定主动减速从后方穿过”。** 2秒横向范围约[-1.265,+0.017]m，3秒约[-1.158,+0.114]m；到达仿真时刻26.04s与24.86s，圆柱最小净距0.369m与0.549m。可以报告这一次更大净距、略短耗时，不能据单轮证明延长时域总能消除局部绕行。','',
'![实际轨迹与速度对照](crossing_horizon_comparison.png)','',
'## 文件、复现与参数','',
'- `videos/`：推荐播放的6段完整视频、1段并排视频、6张预览以及[图例说明](videos/RViz视频与图例说明.md)。均为20fps、H.264/yuv420p；单段1280×872，并排2560×872，无音频。','- `formal/`、`comparison_20/`、`comparison_30/`：原始RViz窗口视频、控制日志、独立观察日志、评估summary.json、RViz相机配置和实际参数快照。完整录像从初始出生附近录至到达后约6秒，未剪掉等待和绕行。','- 整理版只去除RViz菜单/状态栏，并单独加参数标题，六段帧数与各自原始录像一致。`videos_manifest.json`包含校验和、分辨率、帧数、时长和参数；`recording_audit.json`汇总净距与54份受保护文件检查。','- `comparison_configs/`：独立配置副本；控制器、雷达和显示的预测步数同步20/30，dt均0.1s；源码目录通过符号链接复用当前项目，主配置未改。这些链接不构成独立源码归档。','- 视觉节点与控制器不使用Gazebo障碍真值。单独的既有评估观察器只把真值写入recording.jsonl，用于离线净距检查，不回馈控制和显示。净距使用0.3m小车圆盘、0.2m圆柱和采样插值模型，不是接触传感器证明。','- 本次只扩展录制脚本参数和显示launch的prediction_steps选项；默认20不变。任务书算法、两份主配置、预测与风险模块未改。','',
'在ROS桌面终端中，使用全新输出目录重录：','',
'```bash','bash /home/changes/Research/SA_SRM_MPC/results/59_rviz_report_videos_20261201/reproduce.sh /tmp/sa_report_rerecord','```','',
'脚本自动加载ROS与两个overlay。可直接使用tools/scene_video/record_rviz_scenes.py的--mpc-root、--speed-limit、--lidar-config、--prediction-steps选项。package_videos.py与summarize.py用于本目录的整理和报告再生成；为避免覆盖，视频包装器拒绝已有同名文件。','']
(OUT/'README.md').write_text('\n'.join(lines))
legend = '''# RViz视频与图例说明

本目录为2026-12-01重新录制的视频。顶部T表示预测时域，vmax表示小车速度上限，acc_std表示雷达KF的过程加速度标准差（m/s²），REAL TIME表示保持原录制播放速度。速度上限不等于全程实际速度。

| 显示 | 含义 |
|---|---|
| 分层绿、黄、橙、红墙体；淡蓝地面 | 与Gazebo外观对齐的已知静态地图背景；不是雷达实时重建结果 |
| 黑黄车体 | 小车当前姿态 |
| 蓝色线 | 小车已经驶过的历史轨迹 |
| 绿色线 | MPC当前滚动预测的小车未来轨迹；正式版2秒，对照版分别2秒和3秒 |
| 绿色标靶、GOAL | 导航终点 |
| 蓝色圆柱、DYN | 雷达当前按动态处理的跟踪目标；位置和半径来自感知估计 |
| 橙色圆柱、STATIC | 雷达当前判为静止的跟踪目标；无动态箭头和预测椭圆 |
| lidar_编号 | 跟踪器分配的ID；丢失重建时可能变化，不是Gazebo模型名 |
| 红色速度数字 | 多帧雷达位置经KF估计出的目标速度大小；不是仿真真值，也不是小车速度 |
| 红点、粗红箭头 | 目标中心与估计速度方向；箭头长度为估计速度×2秒，两种时域使用相同显示比例 |
| 红色地面线 | 目标未来中心位置预测 |
| 红色圈/椭圆 | 各预测时刻的二维95%位置协方差椭圆；不是实体边缘、安全距离或95%碰撞概率 |
| 黄色粗线 | 当前雷达提取到的墙段 |
| 黄色细圆 | 以雷达为中心的6m动态ROI；不是最大雷达量程 |
| 黄色SRM sum | 当前时域累计动态谱风险代价；不是碰撞概率或百分比 |

椭圆以0.5秒间隔绘制。正式版与2秒对照到2秒，3秒对照到3秒。更远预测通常有更大的协方差。不同预测时域累加的步数不同，不能仅比较SRM sum大小就认定哪个更危险。

同一圆柱可能因感知静动分类变化而变色。蓝/橙表示当前感知分类，不表示已知的真实物体身份。显示节点只消费雷达感知、TF和目标；独立评估日志中的障碍真值不参与显示或控制。

相机与全部视频保持相同：这次画面中起点在上、终点在下；判断左右绕行请结合README轨迹图中的世界坐标，不要把屏幕左右直接等同于车体左右。

详细实际指标和结论边界见[上一级报告](../README.md)。
'''
(OUT/'videos/RViz视频与图例说明.md').write_text(legend)
print(json.dumps(dict(formal=4,comparison=2,safe=receipt['safe_trials'],protected_unchanged=not changed)))
