"""Four side-by-side MP4s, aligned by first control request; all input recordings retained."""
from pathlib import Path
import json,subprocess,hashlib,math
from prepare import OUT,SCENES,PROFILE,save,sha

def probe(p):return json.loads(subprocess.check_output(['ffprobe','-v','error','-show_entries','format=duration:stream=width,height,r_frame_rate,nb_frames','-of','json',str(p)],text=True))
def main():
 videos=OUT/'videos';videos.mkdir(exist_ok=True);receipts=[]
 for scene in SCENES:
  tracks=[]
  for profile in ('uniform_2.0s',PROFILE):
   base=OUT/'media_runs'/profile;d=base/scene;p=base/'videos'/f'{scene}_rviz.mp4'
   stats=json.loads((d/'recording.json').read_text());info=probe(p)
   events=[json.loads(x) for x in (d/'controller.jsonl').open()];req=next(e for e in events if e['event']=='request')
   trim=max(0,req['steady']-stats['recording_begin_steady'])
   # Encoder startup latency is not measured separately: alignment is approximate within capture startup jitter.
   end=float(info['format']['duration'])
   if stats.get('goal_reached'):
    end=min(end,stats['goal_reached']['steady']-stats['recording_begin_steady']+.25)
   duration=end-trim
   assert duration>5
   assert next(s for s in info['streams'] if 'width' in s)['width']>=1800,'Native capture must be HD'
   tracks.append(dict(profile=profile,path=str(p),trim_s=trim,end_s=end,duration_s=duration,stats=stats,info=info,source_sha256=sha(p)))
  dest=videos/f'{scene}_58_vs_nonuniform32_hud.mp4';assert not dest.exists(),dest
  duration=max(t['duration_s'] for t in tracks)
  filters=[]
  for i,t in enumerate(tracks):
   # Pad to an even common height without scaling the native HUD pixels.
   filters.append(f"""[{i}:v]trim=start={t["trim_s"]:.6f}:end={t["end_s"]:.6f},setpts=PTS-STARTPTS,pad=1920:1080:(ow-iw)/2:(oh-ih)/2:color=black,tpad=stop_mode=clone:stop_duration={duration:.6f},drawtext=fontfile=/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf:text='GOAL - FRAME HELD':x=20:y=h-60:fontsize=26:fontcolor=white:box=1:boxcolor=black@0.8:enable='gte(t,{t["duration_s"]:.6f})'[v{i}]""")
  filters.append('[v0][v1]hstack=inputs=2[v]')
  cmd=['ffmpeg','-nostdin','-hide_banner','-v','warning','-i',tracks[0]['path'],'-i',tracks[1]['path'],
   '-filter_complex_threads','1','-filter_complex',';'.join(filters),'-map','[v]','-t',f'{duration:.6f}','-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','19','-pix_fmt','yuv420p','-r','20','-movflags','+faststart',str(dest)]
  with (videos/f'{scene}_packaging.log').open('w') as log:subprocess.run(cmd,check=True,stdout=log,stderr=subprocess.STDOUT)
  info=probe(dest);stream=next(s for s in info['streams'] if 'width' in s)
  assert stream['width']==3840 and stream['height']==1080 and stream['r_frame_rate']=='20/1'
  # Decode the whole finished stream, then make start/middle/end inspection frames.
  subprocess.run(['ffmpeg','-nostdin','-v','error','-i',str(dest),'-f','null','-'],check=True,stdout=subprocess.DEVNULL)
  for tag,t in [('early',min(5,duration*.2)),('middle',duration*.5),('late',max(0,duration-3))]:
   subprocess.run(['ffmpeg','-nostdin','-v','error','-ss',str(t),'-i',str(dest),'-frames:v','1',str(videos/f'{scene}_{tag}.png')],check=True)
  receipts.append(dict(scene=scene,path=str(dest),sha256=sha(dest),media=info,inputs=tracks,
   alignment='Approximate by first request steady time relative to encoder start; separate fresh display runs, no framewise causal pairing',
   whole_stream_decode_passed=True,views=['58-policy uniform 2.0s LEFT','nonuniform 3.2s RIGHT']))
  print('PACKAGED',scene,stream['width'],stream['height'],float(info['format']['duration']),flush=True)
 save(OUT/'videos_manifest.json',receipts)
 (videos/'README.md').write_text('# 4段原生RViz HUD对比视频\n\n左侧：58控制策略、均匀2.0 s；右侧：8×0.10+12×0.20 s、3.2 s非均匀网格。每侧均为本次另外运行的真实RViz窗口录制，1920×1080原生像素；合成3840×1080、20fps，没有修改已有视频。四场景各一段，不挑选表现较好轮次。\n\n这是8轮独立展示运行，不替代16轮正式验收，也不是58历史原始录像。首个控制请求近似对齐，实际启动/编码相位有小幅抖动，不能视作逐帧严格配对。每侧裁至到达后0.25 s；较早结束的一侧保持末帧，并标注GOAL - FRAME HELD，直到另一侧结束。\n\nHUD是RViz原生固定面板，显示实际结果的Raw、/N、五项cost、仿真时刻、速度、worker耗时、采纳状态及占比。旧漂浮黄色cost Marker已关闭；3.2 s面板通过只读日志桥接显示准确非均匀步长，控制源码不改。\n\n展示扩展只安装于本结果目录media_install；主线HUD插件与安装不改。初次展示启动因漏传Gazebo插件路径失败，日志完整保存于media_startup_failure；该批没有控制器结果，不属于性能重跑。另保留media_layout_preview中的画面预检素材：面板遮挡起步轨迹后主动调整布局，未依据性能结果挑选。\n\n'+''.join(f'- [{r["scene"]}]({Path(r["path"]).name})\n' for r in receipts))
 print('All4 native HUD comparisons decoded and packaged')
if __name__=='__main__':main()
