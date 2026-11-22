"""Kinematic obstacle trajectories must never intersect each other."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import math

import pytest

PATH = Path(__file__).resolve().parents[1]/'sa_srm_mpc_ros/tools/r3_scene_geometry.py'
spec = spec_from_file_location('r3_scene_geometry', PATH)
scene = module_from_spec(spec)
spec.loader.exec_module(scene)


def test_original_crossing_static_geometry_is_rejected():
    with pytest.raises(ValueError, match='overlaps'):
        scene.validate_geometry('crossing', [1.1, .6, .2])


def test_revised_crossing_stays_clear_for_arbitrary_times():
    static = (1.65, .6, .2)
    scene.validate_geometry('crossing', static)
    for t in (0., 10., 17.5, 100., 10000.):
        p = scene.obstacle_position('crossing', 'r3_a', t)
        assert math.dist(p, static[:2]) >= .55 - 1e-12


def test_dual_obstacles_stay_clear_even_when_updates_are_asynchronous():
    scene.validate_geometry('dual')
    # Test all combinations, not only positions at the same time.
    for t_a in range(0, 120, 3):
        for t_b in range(0, 120, 3):
            a = scene.obstacle_position('dual', 'r3_a', t_a)
            b = scene.obstacle_position('dual', 'r3_b', t_b)
            assert math.dist(a, b) >= .6 - 1e-12
    before = scene.obstacle_position('dual', 'r3_b', 8.75)
    later = scene.obstacle_position('dual', 'r3_b', 15.)
    assert later[0] == before[0] == pytest.approx(1.7)
    assert later[1] > before[1]


def test_geometry_rejects_nonfinite_and_unsupported_static():
    with pytest.raises(ValueError):
        scene.validate_geometry('crossing', [float('nan'), 0., .2])
    with pytest.raises(ValueError):
        scene.validate_geometry('head_on', [2., 0., .2])
