"""The wall audit must catch collisions between samples and grid-axis errors."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import numpy as np
import pytest


spec = spec_from_file_location('wall_audit', Path(__file__).resolve().parents[1] /
                               'sa_srm_mpc_ros/tools/evaluate_wall_smoke.py')
audit = module_from_spec(spec)
spec.loader.exec_module(audit)


def test_crossing_between_safe_endpoints_is_detected():
    # Endpoint-only checks would miss the obstacle in the middle.
    assert audit.segment_box_distance((-2.,0.), (2.,0.), (-.5,-.5,.5,.5)) == 0.
    assert audit.segment_box_distance((0.,0.), (0.,0.), (-.5,-.5,.5,.5)) == 0.


def test_parallel_and_corner_clearance_are_euclidean():
    box = (0.,0.,1.,1.)
    assert audit.segment_box_distance((-1.,2.),(2.,2.),box) == pytest.approx(1.)
    assert audit.segment_box_distance((2.,2.),(3.,3.),box) == pytest.approx(np.sqrt(2.))
    assert audit.segment_box_distance((-1.,1.),(0.,1.),box) == 0.


def test_top_grid_row_is_positive_y_and_internal_edges_are_removed():
    rows = np.array([[1,1],[0,0]])
    assert audit.occupied_boxes(rows).tolist() == [[-1.,0.,0.,1.],[0.,0.,1.,1.]]
    edges = audit.exposed_edges(rows)
    assert len(edges) == 6
    assert not any(np.allclose(a,(0.,0.)) and np.allclose(b,(0.,1.)) for a,b in edges)


def test_batched_map_audit_retains_intersample_collisions_and_corner_gaps():
    box=np.array([[0.,0.,1.,1.]])
    assert audit.minimum_segment_box_distance([((-2.,.5),(2.,.5))],box)==0.
    assert audit.minimum_segment_box_distance([((-1.,2.),(2.,2.))],box)==pytest.approx(1.)
    assert audit.minimum_segment_box_distance([((2.,2.),(3.,3.))],box)==pytest.approx(np.sqrt(2.))
