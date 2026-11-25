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


def test_expired_restoration_and_unmatched_reset_do_not_poison_following_scans():
    tracker=LidarTracks(max_coast_age=.7)
    ident=tracker.update(1.,[(2.,0.,.2)],[7])['obstacles'][0]['id']
    tracker.tracks[ident]['tracker'].max_gap=.5
    scene=tracker.update(1.6,[],[])
    assert scene['valid'] and not scene['obstacles'] and ident in scene['expired_ids']
    assert scene['visibility_complete'] is False
    again=tracker.update(1.7,[(2.,0.,.2)],[7])
    assert again['valid'] and again['obstacles'][0]['id'] != ident
    assert tracker.update(1.8,[(2.,0.,.2)],[7])['valid']


def test_old_lost_uid_past_tracker_gap_is_not_restored():
    tracker=LidarTracks(max_coast_age=.7)
    ident=tracker.update(1.,[(2.,0.,.2)],[7])['obstacles'][0]['id']
    tracker.update(1.8,[],[])
    tracker.lost_tracks[0]['stamp']=3.
    fresh=tracker.update(6.1,[(2.,0.,.2)],[7])
    assert fresh['valid'] and fresh['obstacles'][0]['id'] != ident
    assert tracker.update(6.2,[(2.,0.,.2)],[7])['valid']


def test_restored_uid_claims_its_observation_once():
    tracker=LidarTracks(max_coast_age=.5,gate=1.)
    ident=tracker.update(1.,[(2.,0.,.2)],[7])['obstacles'][0]['id']
    tracker.update(1.6,[],[])
    result=tracker.update(1.7,[(2.,0.,.2),(2.1,0.,.2)],[7,8])
    assert result['valid'] and len(result['obstacles'])==2
    assert next(x for x in result['obstacles'] if x['id']==ident)['upstream_uid']==7
