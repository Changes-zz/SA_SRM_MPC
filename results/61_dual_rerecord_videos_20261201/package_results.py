"""Package all three recordings without cutting or changing playback speed."""
from pathlib import Path
import hashlib
import json
import subprocess

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
VIDEOS=OUT/'videos'
VIDEOS.mkdir(exist_ok=True)
expected=json.loads((OUT/'source_before.json').read_text())
changed=[name for name,digest in expected.items()
 if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest]
if changed:raise RuntimeError(f'Source changed during recording: {changed}')
entries=[]
for rep in range(1,4):
 dest=OUT/f'run_{rep:02}'/'dual'
 record=json.loads((dest/'recording.json').read_text())
 params=json.loads((dest/'trial.json').read_text())
 summary=json.loads((dest/'summary.json').read_text())
 assert params['horizon']==20 and params['speed_limit_mps']==.28
 source=OUT/f'run_{rep:02}'/'videos/dual_rviz.mp4'
 gaps=summary['dynamic_gap_estimate_m']
 safe=(summary['goal_reached'] and len(gaps)==2 and all(v is not None and v>=.02 for v in gaps.values())
  and summary['minimum_wall_gap_estimate_m'] is not None and summary['minimum_wall_gap_estimate_m']>=.02)
 suffix='' if safe else '_ANOMALY'
 movie=VIDEOS/f'dual_run_{rep:02}{suffix}_T2.0_v0.28.mp4'
 title=f'DUAL | RUN {rep:02}{suffix} | T=2.0s | vmax=0.28m/s | REAL TIME'
 filters=('crop=iw:ih-140:0:92,pad=iw:ih+52:0:52:color=0x202020,'
  'drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:'
  f"text='{title}':x=20:y=14:fontsize=23:fontcolor=white")
 subprocess.run(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-n','-i',str(source),
  '-vf',filters,'-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','18',
  '-pix_fmt','yuv420p','-movflags','+faststart',str(movie)],check=True)
 subprocess.run(['ffmpeg','-nostdin','-v','error','-xerror','-i',str(movie),'-f','null','-'],check=True)
 media=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries',
  'format=duration:stream=width,height,r_frame_rate,nb_frames','-of','json',str(movie)],text=True))
 assert media['streams'][0]['nb_frames']==record['media']['streams'][0]['nb_frames']
 subprocess.run(['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-n','-ss','20',
  '-i',str(movie),'-frames:v','1',str(movie.with_suffix('.jpg'))],check=True)
 gaps=summary['dynamic_gap_estimate_m']
 safe=(summary['goal_reached'] and len(gaps)==2 and all(v is not None and v>=.02 for v in gaps.values())
  and summary['minimum_wall_gap_estimate_m'] is not None and summary['minimum_wall_gap_estimate_m']>=.02)
 entries.append(dict(run=rep,video=str(movie.relative_to(OUT)),
  sha256=hashlib.sha256(movie.read_bytes()).hexdigest(),media=media,parameters=params,
  goal_reached=summary['goal_reached'],goal_stamp=summary['goal_stamp'],safe_model_audit=safe,
  dynamic_gap_estimate_m=gaps,minimum_wall_gap_estimate_m=summary['minimum_wall_gap_estimate_m'],
  acceptance_fraction=summary['acceptance_fraction'],rejection_reasons=summary['rejection_reasons'],
  solve_p95_s=summary['solve_p95_s'],decoded_without_error=True))
 print('PACKAGED',rep,flush=True)
receipt=dict(independent_runs=3,safe_model_audits=sum(e['safe_model_audit'] for e in entries),
 source_files_unchanged=len(expected),entries=entries)
(OUT/'recording_audit.json').write_text(json.dumps(receipt,indent=2)+'\n')
lines=['# dual 场景重新录制三次（2026-12-01）','',
 '沿用当前58版算法，独立重新启动三次同一个dual场景；预测时域2.0秒，dt=0.1秒，N=20，速度上限0.28m/s，雷达过程加速度标准差0.40m/s²。未调参或修改算法。每段保留初始状态到到达后约6秒的完整过程，不剪掉等待或绕行。','',
 '| 录像 | 模型检查 | 时长/s | 到达仿真时刻/s | r3_a净距/m | r3_b净距/m | 最小墙净距/m | 接受率 |',
 '|---|---|---:|---:|---:|---:|---:|---:|']
for e in entries:
 lines.append(f'| [第{e["run"]}次]({e["video"]}) | {"通过" if e["safe_model_audit"] else "异常，勿作成功演示"} | {float(e["media"]["format"]["duration"]):.2f} | '
  f'{e["goal_stamp"]:.2f} | {e["dynamic_gap_estimate_m"]["r3_a"]:.3f} | '
  f'{e["dynamic_gap_estimate_m"]["r3_b"]:.3f} | {e["minimum_wall_gap_estimate_m"]:.3f} | '
  f'{e["acceptance_fraction"]:.2%} |')
lines+=['',f'本次共3轮，{receipt["safe_model_audits"]}/3通过到达及模型净距≥0.02m检查。每轮原始结果均保留；安全通过不代表没有局部回绕或每次SLSQP均收敛。','',
 '用户弃用的60号批次保留在原目录并标记STOPPED_BY_USER，本目录是重新启动的三轮，未替换或混入旧视频。异常轮次在文件名和视频顶部明确标记ANOMALY；三轮均保留，异常轮次不纳入成功统计。','',
 '## 文件说明','',
 '- `videos/`：三段1280×872、20fps、H.264视频及预览。只裁去RViz菜单和状态栏、添加参数标题，与各自原始录像帧数一致，无时间缩放。','- `run_01/`、`run_02/`、`run_03/`：原始完整窗口录像、controller.jsonl、recording.jsonl、summary.json、参数和相机快照。','- `completion.json`保存三次执行的退出码，`recording_audit.json`保存媒体解码检查、SHA256、净距和实际参数。','- 三次使用相同场景和参数，不同ROS调度仍可能造成轨迹及耗时变化。','- Gazebo障碍真值仅由独立评估观察器记录到磁盘用于事后核验；感知、显示和控制使用雷达估计。净距沿用0.3m小车圆盘、0.2m圆柱与采样插值模型。','',
 '画面含义见[本目录图例](videos/RViz视频与图例说明.md)；上一组四场景及2秒/3秒对照见[59号报告](../59_rviz_report_videos_20261201/README.md)。','']
(OUT/'README.md').write_text('\n'.join(lines))
(VIDEOS/'RViz视频与图例说明.md').write_text('''# dual追加录像图例

三段均为2秒预测时域、0.28m/s速度上限。RUN是本次独立重启的次数。蓝色线为小车历史轨迹，绿色线为MPC未来轨迹，绿色GOAL标靶是终点；蓝色DYN圆柱为雷达动态估计，橙色STATIC为当前感知判静态。红箭头是目标估计速度，红线是目标未来中心，红圈/椭圆是95%位置协方差区域，黄色粗线是雷达墙段，黄色细圆是6m动态感知ROI。SRM sum是累计谱风险代价，不是碰撞概率。

acc_std为过程加速度标准差，REAL TIME表示原录制播放速度。起点在画面上方，终点在下方。分类与速度来自雷达跟踪，不来自Gazebo障碍物真值。

[完整图例及椭圆解释](../../59_rviz_report_videos_20261201/videos/RViz视频与图例说明.md)；[三轮实测指标](../README.md)。
''')
print(json.dumps({k:v for k,v in receipt.items() if k!='entries'}),flush=True)
