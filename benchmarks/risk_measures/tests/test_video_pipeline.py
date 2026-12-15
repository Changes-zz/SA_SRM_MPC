import importlib.util
import json
from pathlib import Path
import subprocess
import sys

import pytest

VIDEO=Path(__file__).resolve().parents[1]/'video'
sys.path.insert(0,str(VIDEO))
from common import METHODS
import package_comparison as pkg


def test_alignment():
    frames=[{'frame':i,'steady':10+i/20} for i in range(40)]
    assert pkg.first_request_alignment(frames,[{'event':'request','steady':11}],20)==(20,.5)
    assert pkg.first_request_alignment(frames,[{'event':'request','steady':10.1}],20)==(2,0)
    with pytest.raises(ValueError): pkg.first_request_alignment(frames,[],20)
    with pytest.raises(ValueError): pkg.first_request_alignment([], [{'event':'request','steady':1}],20)


def test_labels_and_escaping():
    title,short,full=pkg.labels(METHODS[3],'dual',6502,'moderate',{'safe_arrival':True,'arrival_s':25.96,'min_circle_gap_m':.42,'min_wall_gap_m':1.7,'worker_p95_ms':48.5})
    assert 'α=0.80' in title and 'SAFE 25.96s' in short and 'σ=0.025m Δt=0.08s' in full
    assert r'\:' in pkg.escape_drawtext('a:b') and r'\%' in pkg.escape_drawtext('100%')
    assert "'" in pkg.escape_drawtext("O'Brien α σ Δ")


def test_ffmpeg_literal_text(tmp_path):
    label=pkg.textfile(tmp_path, 'label.txt', "O'Brien: 100% α σ Δ")
    result=tmp_path/'label.png'
    pkg.ffmpeg(['-f','lavfi','-i','color=s=320x80:d=0.1', '-vf', pkg.draw(label, 2, 2), '-frames:v','1','-threads','1', result])
    assert pkg.probe(result)['width']==320


def test_dry_run():
    out=subprocess.check_output([sys.executable,str(VIDEO/'record_comparison.py'),'--dry-run'],text=True)
    plans=[x for x in out.splitlines() if x.startswith('PLAN ')]
    assert len(plans)==18
    for scene,seed in [('crossing',6402),('dual',6502),('mixed',6604)]:
        assert sum(f'PLAN {scene} {seed} ' in x for x in plans)==6


def test_packaging(tmp_path):
    for i,method in enumerate(METHODS):
        d=tmp_path/'runs'/f'dual_s6502_{method}'; trial=d/'trial'; trial.mkdir(parents=True)
        duration=1.5+i*.3
        subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-y','-f','lavfi','-i',f'color=c=0x{20+i*20:02x}5070:s=320x176:r=10:d={duration}','-c:v','libx264','-threads','1','-pix_fmt','yuv420p',str(d/'native_rviz.mp4')],check=True)
        (d/'capture_frames.jsonl').write_text(''.join(json.dumps({'frame':n,'steady':100+n/10,'wall':200+n/10})+'\n' for n in range(40)))
        (trial/'controller.jsonl').write_text(json.dumps({'event':'request','steady':100.7})+'\n')
        (trial/'summary.json').write_text('{}')
        (trial/'posthoc_metrics.json').write_text(json.dumps({'safe_arrival':i%2==0,'arrival_s':1.2,'min_circle_gap_m':.42,'min_wall_gap_m':1.7,'worker_p95_ms':48.5,'rtf':1,'validity':{'errors':[]}}))
    subprocess.run([sys.executable,str(VIDEO/'package_comparison.py'),'--input',str(tmp_path),'--scenarios','dual','--fps','10'],check=True)
    out=tmp_path/'videos'
    for method in METHODS:
        info=pkg.probe(out/'originals'/'dual'/f'{method}_dual_s6502.mp4')
        assert (info['width'],info['height'],info['codec_name'],info['pix_fmt'])==(1920,1094,'h264','yuv420p')
        assert info['duration']>0
    mosaic=out/'comparison_2x3_dual_s6502.mp4'; info=pkg.probe(mosaic)
    assert (info['width'],info['height'],info['pix_fmt'])==(2880,1200,'yuv420p')
    assert abs(info['duration']-(3-.2))<.25
    data=mosaic.read_bytes(); assert data.index(b'moov')<data.index(b'mdat')
    for image in (out/'keyframes').glob('*.png'):
        assert pkg.probe(image)['width']>0
    assert len(list((out/'keyframes').glob('*.png')))==5
    result=json.loads((out/'summary.json').read_text()); assert {r['method'] for r in result['runs']}==set(METHODS)
    assert all(m in (out/'README.md').read_text() for m in METHODS)
