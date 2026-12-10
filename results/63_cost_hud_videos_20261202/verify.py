from pathlib import Path
import hashlib,json,subprocess,bisect
from build_videos import OUT,SRC,ROOT,probe,KEYS
m=json.loads((OUT/'manifest.json').read_text());checks=[]
for entry in m:
 raw=SRC/'runs'/entry['run']/'videos/crossing_rviz.mp4'
 assert hashlib.sha256(raw.read_bytes()).hexdigest()==entry['raw_sha256']
 trace=SRC/'runs'/entry['run']/'crossing/controller.jsonl'
 assert hashlib.sha256(trace.read_bytes()).hexdigest()==entry['controller_sha256']
 events=[json.loads(s) for s in trace.read_text().splitlines()]
 results=[e for e in events if e['event']=='result'];times=[e['ros'] for e in results]
 samples=json.loads((OUT/'samples'/f'{entry["run"]}.json').read_text())
 for sample in samples:
  expected=results[bisect.bisect_right(times,sample['t_sim'])-1]
  assert expected['costs']==sample['costs'] and expected['ros']==sample['result_ros']
  n=json.loads((SRC/'runs'/entry['run']/'crossing/trial.json').read_text())['horizon']
  assert all(abs(sample['normalized'][k]*n-sample['costs'][k])<=1e-8*max(1,sample['costs'][k]) for k in KEYS)
 checks.append(dict(run=entry['run'],source_hash_unchanged=True,checked_samples=len(samples)))
media={}
for p in sorted((OUT/'videos').glob('*.mp4')):
 d=probe(p);stream=d['streams'][0]
 assert stream['codec_name']=='h264' and int(stream['nb_frames'])>0
 media[p.name]=d
assert len(media)==10,len(media)
protected=json.loads((SRC/'protected_sha256.json').read_text())
assert all(hashlib.sha256((ROOT/k).read_bytes()).hexdigest()==v for k,v in protected.items())
(OUT/'verification.json').write_text(json.dumps(dict(videos=media,sources=checks,protected_files_verified=len(protected),
 alignment='approximate end anchor; not frame timestamp synchronized'),indent=2)+'\n')
for name in ['compare_T2_reference_vs_T4_realtime_hud','quad_T3_T5_T7_T9_hud','T9.0_N90_hud']:
 subprocess.run(['ffmpeg','-nostdin','-v','error','-ss','12','-i',str(OUT/'videos'/f'{name}.mp4'),'-frames:v','1','-y',str(OUT/f'preview_{name}.png')],check=True)
print('Verified 10 videos, raw hashes, normalized costs and protected files')
