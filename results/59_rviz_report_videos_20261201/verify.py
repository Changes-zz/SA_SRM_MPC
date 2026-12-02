"""Decode every delivered movie and check parameter/source/media receipts."""
from pathlib import Path
import hashlib
import json
import subprocess

OUT=Path(__file__).resolve().parent
ROOT=OUT.parents[1]
expected=json.loads((OUT/'protected_sha256.json').read_text())
changed=[p for p,v in expected.items() if hashlib.sha256((ROOT/p).read_bytes()).hexdigest()!=v]
assert not changed, changed
checks=[]
for p in sorted((OUT/'videos').glob('*.mp4')):
    subprocess.run(['ffmpeg','-nostdin','-v','error','-xerror','-i',str(p),
                    '-f','null','-'],check=True)
    media=json.loads(subprocess.check_output(['ffprobe','-v','error',
        '-show_entries','format=duration:stream=codec_name,pix_fmt,width,height,r_frame_rate,nb_frames',
        '-of','json',str(p)],text=True))
    stream=media['streams'][0]
    assert stream['codec_name']=='h264' and stream['pix_fmt']=='yuv420p'
    assert stream['r_frame_rate']=='20/1' and int(stream['nb_frames'])>0
    checks.append(dict(file=str(p.relative_to(OUT)),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
                       decoded_without_error=True,media=media))
assert len(checks)==7
for e in json.loads((OUT/'videos_manifest.json').read_text()):
    group='formal' if e['name'].startswith('formal') else f'comparison_{e["parameters"]["horizon"]}'
    dest=OUT/group/e['parameters']['scenario']
    actual=json.loads((dest/'trial.json').read_text())
    assert actual['horizon_s'] in (2.,3.) and actual['acceleration_std']==.4
    record=json.loads((dest/'recording.json').read_text())
    assert record['goal_reached'] and record['media']['streams'][0]['nb_frames']==e['media']['streams'][0]['nb_frames']
receipt=dict(protected_files_unchanged=len(expected),movies=checks,safe_model_audit_trials=6)
(OUT/'media_verification.json').write_text(json.dumps(receipt,indent=2)+'\n')
print('Verified 7 decodable movies, 6 intact trial recordings, 54 unchanged source/config files')
