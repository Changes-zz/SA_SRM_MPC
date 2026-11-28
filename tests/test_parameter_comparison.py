"""Verify parameter isolation and offline behavior metrics used for comparison."""
import importlib.util
import json
from pathlib import Path

import pytest
import yaml

spec=importlib.util.spec_from_file_location('parameter_study',Path(__file__).resolve().parents[1]/'tools/compare_mpc_parameters.py')
study=importlib.util.module_from_spec(spec)
spec.loader.exec_module(study)


def test_profiles_preserve_algorithm_config_outside_declared_costs(tmp_path):
    output=tmp_path/'study'
    study.prepare(output)
    base=yaml.safe_load((study.ROOT/'config.yaml').read_text())
    integration=(study.ROOT/'integration_config.yaml').read_bytes()
    for name,(r,d,q,v) in study.PROFILES.items():
        folder=output/'profiles'/name
        cfg=yaml.safe_load((folder/'config.yaml').read_text())
        assert cfg['cost']['control_diagonal']==[base['cost']['control_diagonal'][0],r]
        assert cfg['cost']['change_diagonal']==[base['cost']['change_diagonal'][0],d]
        assert cfg['cost']['goal_weight']==q
        cfg['cost']=base['cost']
        assert cfg==base
        assert (folder/'integration_config.yaml').read_bytes()==integration
        assert (folder/'mpc/mpc_solver.py').resolve()==study.ROOT/'mpc/mpc_solver.py'
    study.verify(output)


def test_passing_side_uses_obstacle_velocity_and_stop_events(tmp_path):
    trace=[dict(event='request',ros=2.),
           dict(event='state',ros=2.,x=.6,y=0.,v=.2),
           dict(event='state',ros=4.,x=.6,y=2.,v=.2),
           dict(event='tick',ros=3.,omega=.2,reason='no valid plan'),
           dict(event='solver_failure_stop',ros=3.),
           dict(event='safety_guard_stop',ros=3.2),
           dict(event='result',ros=3.,risk_cost=5.,accepted=True),
           dict(event='goal_reached',ros=10.),
           dict(event='solver_failure_stop',ros=11.)]
    rows=[dict(type='truth',id='r3_a',stamp=t,position=[1.-.2*t,1.]) for t in range(6)]
    rows.extend(dict(type='odom',stamp=r['ros'],position=[r['x'],r['y']]) for r in trace if r['event']=='state')
    for name,values in [('controller.jsonl',trace),('recording.jsonl',rows)]:
        (tmp_path/name).write_text(''.join(json.dumps(r)+'\n' for r in values))
    result=study.extra_metrics(tmp_path)
    assert result['arrival_after_first_request_s']==8.
    assert result['event_counts']['solver_failure_stop']==1
    assert result['event_counts']['safety_guard_stop']==1
    assert result['passing_events'][0]['side']=='behind'
    assert result['passing_events'][0]['obstacle_vx']==pytest.approx(-.2)
    assert result['peak_srm']==5.
