import numpy as np
import pytest
from sa_srm_mpc_ros.lidar_tracks import LidarTracks


def test_coasting_expiry_and_reacquisition():
    tracks = LidarTracks(max_age=.3, max_coast_age=.7)
    assert tracks.update(1., [])['obstacles'] == []
    first = tracks.update(1.1, [(2., 0., .22)])
    ident = first['obstacles'][0]['id']
    second = tracks.update(1.2, [(2.04, 0., .21)])
    covariance = np.array(second['obstacles'][0]['covariance'])
    coast = tracks.update(1.3, [])
    assert coast['valid'] and coast['obstacles'][0]['id'] == ident
    assert coast['obstacles'][0]['status'] == 'coasting'
    assert np.trace(np.array(coast['obstacles'][0]['covariance'])[:2,:2]) > np.trace(covariance[:2,:2])
    gone = tracks.update(2., [])
    assert gone['valid'] and gone['obstacles'] == [] and gone['expired_ids'] == [ident]
    assert not gone['visibility_complete']
    again = tracks.update(2.1, [(2.3, 0., .21)])
    assert again['obstacles'][0]['id'] != ident


def test_radius_outlier_rolls_out_and_has_lower_bound():
    tracks = LidarTracks()
    for i, radius in enumerate([.2, .2, .4, .2, .2, .2, .2, .2]):
        scene = tracks.update(1.+i*.1, [(2., 0., radius)])
    assert scene['obstacles'][0]['radius'] == pytest.approx(.2)


def test_ordering_and_invalid_measurements_are_rejected():
    tracks = LidarTracks()
    tracks.update(1., [(1., 0., .2)])
    with pytest.raises(ValueError): tracks.update(1., [])
    with pytest.raises(ValueError): tracks.update(1.1, [(float('nan'), 0., .2)])
    assert tracks.update(1.1, [(1., 0., .2)])['valid']
    tracks.reset()
    assert tracks.update(.2, [])['valid']


def test_multiple_observations_remain_distinct_when_order_changes():
    tracks = LidarTracks()
    first = tracks.update(1., [(1., 0., .2), (3., 0., .2)])['obstacles']
    second = tracks.update(1.1, [(3.05, 0., .2), (1.05, 0., .2)])['obstacles']
    assert [item['id'] for item in first] == [item['id'] for item in second]
    assert second[0]['mean'][0] < second[1]['mean'][0]


def test_upstream_uid_reordering_does_not_swap_known_tracks():
    tracks = LidarTracks(gate=1.)
    initial = tracks.update(1., [(1.,0.,.2),(1.5,0.,.2)], [10,11])['obstacles']
    later = tracks.update(1.1, [(1.3,0.,.2),(1.2,0.,.2)], [11,10])['obstacles']
    assert [item['id'] for item in later] == [item['id'] for item in initial]
    assert [item['upstream_uid'] for item in later] == [10,11]


def test_lost_track_resolves_when_seen_or_scan_proves_clear():
    tracker=LidarTracks(max_coast_age=.5)
    tracker.update(1.,[(2.,0.,.2)], [7], (0.,0.),6.)
    lost=tracker.update(1.6,[], [], (0.,0.),6.)
    assert not lost['visibility_complete'] and lost['occlusion_count']==1
    assert not tracker.update(1.7,[], [], (0.,0.),6.)['visibility_complete']
    recovered=tracker.update(1.8,[(2.,0.,.2)], [7], (0.,0.),6.)
    assert recovered['visibility_complete'] and recovered['occlusion_count']==0
    tracker.update(2.4,[], [], (0.,0.),6.)
    assert tracker.update(2.5,[], [], (0.,0.),6., lambda xy: True)['visibility_complete']


def test_exiting_roi_does_not_set_occlusion_flag():
    tracker=LidarTracks()
    tracker.update(1.,[(7.,0.,.2)], [1],(0.,0.),6.)
    scene=tracker.update(1.1,[], [],(0.,0.),6.)
    assert scene['visibility_complete'] and scene['occlusion_count']==0
