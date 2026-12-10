import importlib.util
from pathlib import Path
import numpy as np
import pytest

spec = importlib.util.spec_from_file_location('lidar_evaluate', Path(__file__).parents[1] / 'tools/lidar_evaluate.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_source_time_alignment_detection_and_nees():
    rows = []
    for t in np.arange(1., 2.51, .02):
        rows.append({'type': 'truth', 'id': 'a', 'stamp': float(t), 'frame': 'world', 'position': [float(t), 0.]})
    for t in (1.4, 1.5, 1.6):
        circles = [] if t == 1.5 else [[t+.05, 0., .22, .2]]
        rows.append({'type': 'raw', 'stamp': t, 'sensor_world': [0., 0.], 'circles': circles})
        rows.append({'type': 'scene', 'stamp': t, 'valid': True, 'obstacles': [
            {'mean': [t, 0., 1., 0.], 'covariance': np.eye(4).tolist()}]})
    result = module.evaluate(rows)
    assert result['expected_targets'] == 3
    assert result['detection_rate'] == pytest.approx(2/3)
    assert result['longest_miss_observed_s'] == pytest.approx(.1)
    assert result['raw_position_rmse_m'] == pytest.approx(.05)
    assert result['nees_4d_samples'] == 3
    assert result['nees_4d_mean'] == pytest.approx(0., abs=1e-20)
