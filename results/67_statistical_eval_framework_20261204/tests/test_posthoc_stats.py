"""Deterministic geometry/time/statistics fixtures, no simulator required."""
import importlib.util
import json
from pathlib import Path
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


pm = load('posthoc_metrics')
sa = load('stats_analyze')


def fixture_trial(path, sample_dt=.1, missing_truth=False, goal=True):
    path.mkdir()
    trial = dict(config_name='58_baseline', scenario='crossing', group='nominal', seed_id=0,
                 goal=[1., 0.], seconds_limit_wall=90, expected_obstacle_ids=['r3_a'])
    (path / 'trial.json').write_text(json.dumps(trial))
    grid = np.zeros((12, 12), int); grid[0] = 1; grid[-1] = 1
    grid[:, 0] = 1; grid[:, -1] = 1
    np.savetxt(path / 'map.txt', grid, fmt='%d')
    rows = []
    for t in np.arange(0., 2. + 1e-9, sample_dt):
        rows.append(dict(type='odom', stamp=float(t), position=[float(t / 2), 0.], velocity=[.5, 0.], yaw=0.))
        if not missing_truth:
            rows.append(dict(type='truth', id='r3_a', frame='world', stamp=float(t), position=[.5, 2.]))
    (path / 'recording.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in rows))
    trace = [dict(event='request', ros=0.), dict(event='watchdog_tick', ros=0., steady=100.),
             dict(event='watchdog_tick', ros=2., steady=102.),
             dict(event='result', ros=1., elapsed=.06, accepted=True, status=0, message='budget_candidate')]
    if goal:
        trace.append(dict(event='goal_reached', ros=2.))
    (path / 'controller.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in trace))
    return path


def test_known_geometry_and_sampling_invariance(tmp_path):
    a = pm.compute_metrics(fixture_trial(tmp_path / 'a', .1))
    b = pm.compute_metrics(fixture_trial(tmp_path / 'b', .05))
    assert a['safe_arrival'] and b['safe_arrival']
    assert a['arrival_s'] == 2.
    assert a['path_length_m'] == pytest.approx(1.)
    assert a['min_circle_gap_m'] == pytest.approx(1.5)
    assert a['min_wall_gap_m'] == pytest.approx(3.7)
    assert a['rtf'] == pytest.approx(1.)
    assert a['raw_slsqp_success_basis'].startswith('status_zero_proxy')
    assert a['budget_candidate_fraction'] == 1.
    for key in ('posthoc_risk_mean', 'posthoc_risk_integral', 'mean_speed_mps', 'acceleration_rms_mps2'):
        assert a[key] == pytest.approx(b[key], abs=1e-10)


def test_missing_truth_never_safe(tmp_path):
    a = pm.compute_metrics(fixture_trial(tmp_path / 'a', missing_truth=True))
    assert a['successful_arrival']
    assert not a['safe_arrival']
    assert not a['validity']['truth_complete']
    assert a['posthoc_risk_mean'] is None
    assert a['time_penalized_s'] == 90.


def test_timeout_kept_with_null_arrival(tmp_path):
    a = pm.compute_metrics(fixture_trial(tmp_path / 'a', goal=False))
    assert not a['safe_arrival']
    assert a['arrival_s'] is None
    assert a['time_penalized_s'] == 90.


def test_bad_json_cannot_be_safe(tmp_path):
    path = fixture_trial(tmp_path / 'a')
    with (path / 'recording.jsonl').open('a') as f:
        f.write('{truncated')
    a = pm.compute_metrics(path)
    assert not a['safe_arrival']
    assert a['validity']['errors']


def test_exact_moving_discs_intersample_collision():
    robot = (np.array([0., 1.]), np.array([[0., 0.], [2., 0.]]))
    obstacle = (np.array([0., 1.]), np.array([[1., -1.], [1., 1.]]))
    # Override gap threshold through dense source stamps to honor support guard.
    grid = np.linspace(0., 1., 11)
    robot = (grid, pm.interpolate(*robot, grid))
    obstacle = (grid, pm.interpolate(*obstacle, grid))
    assert pm.continuous_disc_gap(robot, obstacle, 0., 1.) == pytest.approx(-.5)


def test_time_weighting_and_contiguous_episodes():
    total, episodes = pm.linear_duration_below(np.arange(5.), np.array([1., -1., -1., 1., -1.]), 0.)
    assert total == pytest.approx(2.5)
    assert episodes == pytest.approx([2., .5])
    # Nonuniform samples still integrate the same linear crossing.
    assert pm.linear_duration_below(np.array([0., .25, 1.]), np.array([1., .5, -1.]), 0.)[0] == pytest.approx(.5)
    assert pm.time_mean(np.array([0., 1., 3.]), np.array([0., 1., 1.])) == pytest.approx(2.5 / 3.)


def test_missing_interpolation_support():
    assert pm.supported(np.array([0., .1, 1.]), np.array([-.1, 0., .05, .4, 1., 1.1])).tolist() == [False, True, True, False, True, False]
    total, episodes = pm.linear_duration_below(np.arange(5.), np.array([-1., -1., np.nan, -1., -1.]), 0.)
    assert total == 2.
    assert episodes == [1., 1.]


def row(config, seed, value, arrived=True):
    return dict(config_name=config, group='nominal', scenario='crossing', seed_id=seed,
                safe_arrival=arrived, successful_arrival=arrived, arrival_s=value if arrived else None,
                time_penalized_s=value if arrived else 90.)


def test_paired_keys_not_row_positions_and_missing():
    rows = [row('a', 1, 20.), row('a', 2, 40.), row('b', 2, 42.), row('b', 1, 21.), row('a', 3, 30.)]
    p = sa.paired_analysis(rows, 'a', 'b')
    assert p['metrics']['arrival_s']['mean'] == 1.5
    assert p['metrics']['arrival_s']['losses'] == 2
    assert p['missing_in_comparison'] == [['crossing', 'nominal', 3]]
    assert p['missing_in_baseline'] == []


def test_duplicate_key_rejected():
    with pytest.raises(ValueError, match='Duplicate'):
        sa.paired_analysis([row('a', 1, 1), row('a', 1, 2)], 'a', 'b')


def test_zero_deltas_wilcoxon_and_bootstrap():
    rows = [row('a', i, 10. + i) for i in range(5)] + [row('b', i, 10. + i) for i in range(5)]
    a = sa.paired_analysis(rows, 'a', 'b')['metrics']['arrival_s']
    assert a['wilcoxon_two_sided_p'] == 1.
    assert a['mean_bootstrap_95_ci'] == [0., 0.]
    assert a['ties'] == 5
    assert sa.bootstrap_mean_ci([1., 2., 8.], 'same') == sa.bootstrap_mean_ci([1., 2., 8.], 'same')


def test_wilson_and_failed_trials_retained():
    ci = sa.wilson_interval(10, 10)
    assert ci == pytest.approx([.7224672, 1.], abs=1e-6)
    report = sa.analyze([row('58_baseline', 0, 10.), row('58_baseline', 1, 1., False)])
    group = report['single_configuration'][0]
    assert group['n'] == 2
    assert group['safe_success_rate'] == .5
    assert group['metrics']['arrival_s']['n'] == 1
    assert group['metrics']['arrival_s']['missing_count'] == 1
    assert group['metrics']['time_penalized_s']['mean'] == 50.
    assert report['paired_status'] == 'not_available'
    assert report['paired_comparisons'] == []


def test_holm_family():
    assert sa.holm([.01, .04, .03, None]) == pytest.approx([.03, .06, .06, None])


def as_mixed_with_receipt_static(path, static_moves=False, static_starts=.0):
    trial = json.loads((path / 'trial.json').read_text())
    trial.update(scenario='mixed', expected_obstacle_ids=['r3_a', 'r3_static'])
    (path / 'trial.json').write_text(json.dumps(trial))
    with (path / 'recording.jsonl').open('a') as f:
        for t in np.arange(static_starts, 2. + 1e-9, .1):
            f.write(json.dumps(dict(type='truth', id='r3_static', frame='world', stamp=float(t),
                stamp_basis='clock_at_model_states_receipt', position=[3. + (.1 * t if static_moves else 0.), 2.])) + '\n')
    return path


def test_constant_static_receipt_truth_supported(tmp_path):
    path = as_mixed_with_receipt_static(fixture_trial(tmp_path / 'a'))
    out = pm.compute_metrics(path)
    assert out['safe_arrival']
    assert out['validity']['truth_complete']
    assert out['validity']['truth_basis_by_id']['r3_static'] == 'receipt_stamp_constant_static_verified_no_extrapolation'
    assert out['validity']['receipt_truth_audit']['r3_static']['constant_static_verified']
    assert not out['validity']['source_stamped_truth']


def test_moving_static_receipt_truth_rejected(tmp_path):
    path = as_mixed_with_receipt_static(fixture_trial(tmp_path / 'a'), static_moves=True)
    out = pm.compute_metrics(path)
    assert not out['safe_arrival']
    assert not out['validity']['receipt_truth_audit']['r3_static']['constant_static_verified']
    assert 'r3_static' not in out['validity']['truth_basis_by_id']


def test_dynamic_receipt_truth_still_rejected(tmp_path):
    path = fixture_trial(tmp_path / 'a')
    rows = [json.loads(x) for x in (path / 'recording.jsonl').read_text().splitlines()]
    for row in rows:
        if row.get('type') == 'truth':
            row['stamp_basis'] = 'clock_at_model_states_receipt'
    (path / 'recording.jsonl').write_text(''.join(json.dumps(x) + '\n' for x in rows))
    out = pm.compute_metrics(path)
    assert not out['safe_arrival']
    assert not out['validity']['receipt_truth_audit']['r3_a']['constant_static_verified']


def test_static_receipt_never_extrapolated_to_before_spawn(tmp_path):
    path = as_mixed_with_receipt_static(fixture_trial(tmp_path / 'a'), static_starts=.5)
    out = pm.compute_metrics(path)
    assert not out['safe_arrival']
    assert not out['validity']['truth_complete']
    assert 0. < out['validity']['common_grid_coverage'] < 1.
    assert out['risk_supported_duration_s'] <= 1.5 + 1e-9
