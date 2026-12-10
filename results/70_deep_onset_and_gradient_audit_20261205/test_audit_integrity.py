"""Byte-level input checks and independent replay, timeline, and derivative checks."""
import sys
sys.dont_write_bytecode = True
import csv
import hashlib
import json
import math
import subprocess
import pytest
from replay import B, ROOT, OUT, NOMINAL, TRIALS, MIX, np, load_trace, capture, online_reference


def read(name):
    def invalid(s):
        raise ValueError('nonfinite JSON '+s)
    return json.loads((OUT/name).read_text(),parse_constant=invalid)


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1<<20),b''):
            h.update(chunk)
    return h.hexdigest()


def test_protected_manifest():
    original=json.loads((B/'protected_sha256.json').read_text())
    assert len(original)==230
    assert {p:sha(ROOT/p) for p in original}==original


def test_read_only_inputs_and_git_status():
    snap=read('input_snapshot.json')
    actual={}
    for folder in snap['folders']:
        for path in (ROOT/folder).rglob('*'):
            if path.is_symlink():
                actual[str(path.relative_to(ROOT))]='link:'+str(path.readlink())
            elif path.is_file():
                actual[str(path.relative_to(ROOT))]=sha(path)
    assert actual==snap['files']
    status=subprocess.check_output(['git','--no-optional-locks','status','--short','--untracked-files=no'],cwd=ROOT,text=True)
    assert status==snap['tracked_status']


@pytest.fixture(scope='module')
def timelines():
    return read('onset_timelines.json')


@pytest.fixture(scope='module')
def audit():
    return read('status8_audit.json')


@pytest.mark.parametrize('name,ident',[(NOMINAL[0],161),(NOMINAL[1],66),
                         (NOMINAL[2],185),(NOMINAL[3],146),('dual_seed02_impaired_no_srm',65)])
def test_reconstructed_costs_and_theta(name,ident):
    q,r,_=load_trace(name)
    c=capture(name,q[ident],r)
    ref=online_reference(c['problem'],r[ident])
    assert c['problem'].no>0 and ref['max_theta_error']<1e-11
    assert ref['max_cost_error']<1e-8
    assert c['warm']==r[ident]['warm_started']


def test_timelines(timelines):
    assert set(timelines)==set(TRIALS+[MIX])
    with (OUT/'onset_summary.csv').open() as fp:
        summary={r['trial']:r for r in csv.DictReader(fp)}
    for name,t in timelines.items():
        q,r,_=load_trace(name)
        fs=t['frames']
        ids=[f['plan_id'] for f in fs]
        assert ids==[i for i in q if ids[0]<=i<=ids[-1]]
        assert ids[0]<=max(min(q),t['onset']-20) and t['onset']<=t['anchor']<=ids[-1]
        stamp=t['stall']['stamp'] if t['stall'] else t['closest']['stamp']
        assert int(summary[name]['onset'])==t['onset']==next(f['plan_id'] for f in fs if stamp-15<=f['ros']<=stamp and f['triggers'])
        for f in fs:
            i=f['plan_id']
            assert f['request_line']==q[i]['line'] and f['result_line']==r.get(i,{}).get('line')
            assert len(f['state'])==4 and f['static']==sorted(f['static'],key=lambda c:c['surface_gap'])
            assert len(f['static'])==min(3,len(q[i]['static_obstacles']))
            assert len(f['dynamic'])==len(q[i]['obstacles'])
            for o in f['dynamic']:
                assert o['sigma_max']>=0 and 0<=o['theta_max']<=5
            if f['result']['costs']:
                assert len(f['predicted'])==5 and f['elapsed_ms']>=0
            for o in f['truth'].values():
                s=o['support']
                assert s[0]<=f['state_stamp']<=s[-1] and s[-1]-s[0]<=.25
                assert len(o['pos'])==2
        assert t['closest']['gap']>=t['metrics']['min_circle_gap_m']-1e-9


def test_raw_links_and_warm_escape_windows(timelines):
    for name,ident in [(NOMINAL[0],162),(NOMINAL[3],219)]:
        f=next(f for f in timelines[name]['frames'] if f['plan_id']==ident)
        origin=f['static'][0]['segment_origin']
        assert not origin['removed'] and origin['error']<1e-9
        assert abs(origin['length']/(2*origin['subdivisions'])-f['static'][0]['r'])<1e-9
    for name,start in [(NOMINAL[1],65),(NOMINAL[2],170)]:
        fs=[f for f in timelines[name]['frames'] if 'escape_replay' in f]
        assert [f['plan_id'] for f in fs]==list(range(start,start+16))
        for f in fs:
            z=f['escape_replay']
            assert len(z['presets'])==13 and bool(z['prior'])==f['result']['warm_started']


def test_fd_and_controlled_runs(audit):
    with (OUT/'gradient_check.csv').open() as fp:
        rows=list(csv.DictReader(fp))
    lookup={(r['trial'],int(r['plan_id']),r['seed'],r['point'],float(r['eps']),r['quantity']):r for r in rows}
    assert len(lookup)==len(rows)
    expected=set()
    feasible={8:0,0:0}
    for f in audit['frames']:
        assert f['min_dyn_gap1']>=.02 and f['min_static_gap0']>=.02
        assert f['reference']['max_cost_error']<1e-8 and f['reference']['max_theta_error']<1e-11
        if f['feasibility']['logged_path_passes_guard']:
            feasible[f['online_status']]+=1
        variants=f['variants']
        assert len({m['start_hash'] for m in variants})==len({m['sample_hash'] for m in variants})==1
        assert {(m['mode'],m['probe']) for m in variants}=={('adaptive',p) for p in
            ('baseline','scale1000','scale1000_matched_ftol','explicit','unaggregated')}|{(p,'baseline') for p in ('theta0','theta5','no_srm')}
        for m in variants:
            assert m['nit']>=1 and m['nfev']>=1 and m['wall_ms']>0
            assert m['reverse_communication']['exit']['mode']==m['status']
        for d in f['diagnostics']:
            assert set(d['points'])=={'x0','x_final'}
            for pt,det in d['points'].items():
                assert len(det['x'])==40 and det['beta']>=100
                for eps in (1e-6,1e-7):
                    for k in ('total','risk','goal','control','static_slack','dynamic_slack','static_KS_jac','dynamic_jac','rollout_jac'):
                        key=(f['trial'],f['plan_id'],d['seed'],pt,eps,k)
                        expected.add(key)
                        row=lookup[key]
                        assert all(math.isfinite(float(row[z])) for z in ('max_abs','max_rel','rel_inf','cosine'))
                        assert float(row['rel_inf'])<1e-5 and float(row['cosine'])>.99999
    assert expected==set(lookup) and min(feasible.values())>=8
