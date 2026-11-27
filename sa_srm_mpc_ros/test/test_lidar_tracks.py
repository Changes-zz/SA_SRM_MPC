import numpy as np
import pytest
from sa_srm_mpc_ros.lidar_tracks import LidarTracks


def seed(tracker, stamp, *args, **kwargs):
    """Confirm fixtures before exercising established-track behavior."""
    tracker.update(stamp-.01, *args, **kwargs)
    return tracker.update(stamp, *args, **kwargs)


def test_coasting_expiry_and_reacquisition():
    tracks = LidarTracks(max_age=.3, max_coast_age=.7)
    assert seed(tracks,1., [])['obstacles'] == []
    first = seed(tracks,1.1, [(2., 0., .22)])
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
    seed(tracks,1., [(1., 0., .2)])
    with pytest.raises(ValueError): seed(tracks,1., [])
    with pytest.raises(ValueError): tracks.update(1.1, [(float('nan'), 0., .2)])
    assert tracks.update(1.1, [(1., 0., .2)])['valid']
    tracks.reset()
    assert tracks.update(.2, [])['valid']


def test_multiple_observations_remain_distinct_when_order_changes():
    tracks = LidarTracks()
    first = seed(tracks,1., [(1., 0., .2), (3., 0., .2)])['obstacles']
    second = tracks.update(1.1, [(3.05, 0., .2), (1.05, 0., .2)])['obstacles']
    assert [item['id'] for item in first] == [item['id'] for item in second]
    assert second[0]['mean'][0] < second[1]['mean'][0]


def test_upstream_uid_reordering_does_not_swap_known_tracks():
    tracks = LidarTracks(gate=1.)
    initial = seed(tracks,1., [(1.,0.,.2),(1.5,0.,.2)], [10,11])['obstacles']
    later = tracks.update(1.1, [(1.3,0.,.2),(1.2,0.,.2)], [11,10])['obstacles']
    assert [item['id'] for item in later] == [item['id'] for item in initial]
    assert [item['upstream_uid'] for item in later] == [10,11]


def test_lost_track_resolves_when_seen_or_scan_proves_clear():
    tracker=LidarTracks(max_coast_age=.5)
    seed(tracker,1.,[(2.,0.,.2)], [7], (0.,0.),6.)
    lost=tracker.update(1.6,[], [], (0.,0.),6.)
    assert not lost['visibility_complete'] and lost['occlusion_count']==1
    assert not tracker.update(1.7,[], [], (0.,0.),6.)['visibility_complete']
    recovered=tracker.update(1.8,[(2.,0.,.2)], [7], (0.,0.),6.)
    assert recovered['visibility_complete'] and recovered['occlusion_count']==0
    tracker.update(2.4,[], [], (0.,0.),6.)
    assert tracker.update(2.5,[], [], (0.,0.),6., lambda xy: True)['visibility_complete']


def test_exiting_roi_does_not_set_occlusion_flag():
    tracker=LidarTracks()
    seed(tracker,1.,[(7.,0.,.2)], [1],(0.,0.),6.)
    scene=tracker.update(1.1,[], [],(0.,0.),6.)
    assert scene['visibility_complete'] and scene['occlusion_count']==0


def test_outside_birth_is_excluded_without_losing_inside_uid_alignment():
    tracker=LidarTracks()
    scene=seed(tracker,1.,[(7.,0.,.2),(2.,0.,.2)],[11,22],(0.,0.),6.)
    assert len(scene['obstacles'])==1 and scene['obstacles'][0]['upstream_uid']==22
    ident=scene['obstacles'][0]['id']
    later=tracker.update(1.1,[(7.,0.,.2),(2.01,0.,.2)],[11,22],(0.,0.),6.)
    assert [o['id'] for o in later['obstacles']]==[ident]
    assert later['visibility_complete'] and not later['expired_ids']


def test_expired_restoration_and_unmatched_reset_do_not_poison_following_scans():
    tracker=LidarTracks(max_coast_age=.7)
    ident=seed(tracker,1.,[(2.,0.,.2)],[7])['obstacles'][0]['id']
    tracker.tracks[ident]['tracker'].max_gap=.5
    scene=tracker.update(1.6,[],[])
    assert scene['valid'] and not scene['obstacles'] and ident in scene['expired_ids']
    assert scene['visibility_complete'] is False
    again=tracker.update(1.7,[(2.,0.,.2)],[7])
    assert again['valid'] and again['obstacles'][0]['id'] != ident
    assert tracker.update(1.8,[(2.,0.,.2)],[7])['valid']


def test_old_lost_uid_past_tracker_gap_is_not_restored():
    tracker=LidarTracks(max_coast_age=.7)
    ident=seed(tracker,1.,[(2.,0.,.2)],[7])['obstacles'][0]['id']
    tracker.update(1.8,[],[])
    tracker.lost_tracks[0]['stamp']=3.
    fresh=tracker.update(6.1,[(2.,0.,.2)],[7])
    assert fresh['valid'] and not fresh['obstacles'] and fresh['tentative_count']==1
    confirmed=tracker.update(6.2,[(2.,0.,.2)],[7])
    assert confirmed['obstacles'][0]['id'] != ident


def test_restored_uid_claims_its_observation_once():
    tracker=LidarTracks(max_coast_age=.5,gate=1.)
    ident=seed(tracker,1.,[(2.,0.,.2)],[7])['obstacles'][0]['id']
    tracker.update(1.6,[],[])
    result=tracker.update(1.7,[(2.,0.,.2),(2.1,0.,.2)],[7,8])
    assert result['valid'] and len(result['obstacles'])==1
    assert result['tentative_count']==1 and len(tracker.tracks)==2
    assert next(x for x in result['obstacles'] if x['id']==ident)['upstream_uid']==7


def test_replacement_upstream_uid_keeps_unique_close_scan_track():
    tracker=LidarTracks()
    first=seed(tracker,1.,[(2.,0.,.2)],[7])['obstacles'][0]
    changed=tracker.update(1.1,[(2.02,0.,.2)],[8])
    assert len(changed['obstacles'])==1 and changed['obstacles'][0]['id']==first['id']
    assert changed['obstacles'][0]['upstream_uid']==8
    assert changed['visibility_complete'] and changed['obstacles'][0]['status']=='active'


def test_ambiguous_uid_replacement_does_not_merge_nearby_tracks():
    tracker=LidarTracks(gate=.35)
    seed(tracker,1.,[(2.,0.,.2),(2.1,0.,.2)],[7,8])
    changed=tracker.update(1.1,[(2.04,0.,.2)],[9])
    assert len(changed['obstacles'])==2
    assert changed['tentative_count']==1
    assert sum(o['status']=='coasting' for o in changed['obstacles'])==2
    assert not all(o['status']=='active' for o in changed['obstacles'])


def test_turning_target_new_uid_reconciles_lost_without_old_velocity():
    tracker = LidarTracks(max_coast_age=.5, max_lost_age=2.5, v_turn_allowance=.5)
    ident = seed(tracker,1., [(2.,0.,.2)], [7])['obstacles'][0]['id']
    tracker.update(1.6, [], [])
    tracker.lost_tracks[0]['velocity'] = np.array([-.3,0.])
    # Prediction is 1.7 m, return is 2.35 m; beyond the old 0.35 m gate.
    result = tracker.update(2.6, [(2.35,0.,.2)], [8])
    assert result['lost_reconciled_ids'] == [ident]
    assert result['visibility_complete'] and not result['lost_aged_out_ids']
    assert result['obstacles'][0]['id'] != ident
    np.testing.assert_allclose(result['obstacles'][0]['mean'][2:], 0.)


def test_lost_retirement_is_finite_and_diagnostic_even_behind_wall():
    tracker = LidarTracks(max_coast_age=.5, max_lost_age=2.5)
    ident = seed(tracker,1., [(2.,0.,.2)], [7])['obstacles'][0]['id']
    assert not tracker.update(1.6, [], [], clear_region=lambda xy: False)['visibility_complete']
    assert not tracker.update(3.5, [], [], clear_region=lambda xy: False)['visibility_complete']
    scene = tracker.update(3.6, [], [], clear_region=lambda xy: False)
    assert scene['lost_aged_out_ids'] == [ident] and scene['visibility_complete']
    assert not tracker.update(3.7, [], [])['lost_aged_out_ids']


def test_ambiguous_lost_reconciliation_preserves_all_hypotheses():
    tracker = LidarTracks(max_coast_age=.5)
    seed(tracker,1., [(2.,0.,.2),(2.5,0.,.2)], [7,8])
    tracker.update(1.6, [], [])
    result = tracker.update(2.1, [(2.3,0.,.2)], [9])
    assert not result['lost_reconciled_ids'] and result['occlusion_count'] == 2
    assert not result['visibility_complete']


def test_existing_neighbour_cannot_cancel_an_unrelated_lost_track():
    tracker = LidarTracks(max_coast_age=.5)
    seed(tracker,1., [(2.,0.,.2),(2.5,0.,.2)], [7,8])
    tracker.update(1.3, [(2.5,0.,.2)], [8])
    result = tracker.update(1.6, [(2.5,0.,.2)], [8])
    assert not result['lost_reconciled_ids'] and result['occlusion_count'] == 1


@pytest.mark.parametrize('kwargs', [{'max_lost_age':0.}, {'max_lost_age':float('inf')}, {'v_turn_allowance':-.1}])
def test_invalid_lost_parameters_are_rejected(kwargs):
    with pytest.raises(ValueError): LidarTracks(**kwargs)


def test_two_new_detections_cannot_both_claim_one_lost_hypothesis():
    tracker = LidarTracks(max_coast_age=.5)
    seed(tracker,1., [(2.,0.,.2)], [7])
    tracker.update(1.6, [], [])
    result = tracker.update(2.1, [(2.1,0.,.2),(2.3,0.,.2)], [8,9])
    assert not result['lost_reconciled_ids'] and result['occlusion_count'] == 1


def test_new_birth_requires_two_consecutive_hits_then_can_coast():
    tracker=LidarTracks()
    first=tracker.update(1.,[(2.,0.,.2)],[7])
    assert first['obstacles']==[] and first['tentative_count']==1
    assert not first['visibility_complete'] and first['occlusion_count']==0
    ident=next(iter(tracker.tracks))
    assert tracker.tracks[ident]['status']=='tentative'
    second=tracker.update(1.1,[(2.01,0.,.2)],[7])
    assert second['obstacles'][0]['id']==ident
    assert second['obstacles'][0]['status']=='active' and second['tentative_count']==0
    assert second['visibility_complete'] and tracker.tracks[ident]['hits']==2
    coast=tracker.update(1.2,[],[])
    assert coast['obstacles'][0]['status']=='coasting'


def test_one_frame_flash_dies_without_coasting_or_lost_hypothesis():
    tracker=LidarTracks()
    tracker.update(1.,[(2.,0.,.2)],[7])
    ident=next(iter(tracker.tracks))
    missing=tracker.update(1.1,[],[])
    assert not missing['obstacles'] and missing['tentative_discarded_ids']==[ident]
    assert missing['visibility_complete'] and missing['occlusion_count']==0
    assert not tracker.tracks and not tracker.lost_tracks
    again=tracker.update(1.2,[(2.,0.,.2)],[7])
    assert again['obstacles']==[] and next(iter(tracker.tracks))!=ident


def test_tentative_missing_among_confirmed_tracks_only_removes_the_birth():
    tracker=LidarTracks()
    seed(tracker,1.,[(2.,0.,.2)],[7])
    tracker.update(1.1,[(2.,0.,.2),(4.,0.,.2)],[7,8])
    scene=tracker.update(1.2,[(2.,0.,.2)],[7])
    assert len(scene['obstacles'])==1 and scene['obstacles'][0]['upstream_uid']==7
    assert len(scene['tentative_discarded_ids'])==1 and not tracker.lost_tracks


def test_tentative_cannot_confirm_across_a_stale_scan_gap():
    tracker=LidarTracks(max_age=.3)
    tracker.update(1.,[(2.,0.,.2)],[7]);ident=next(iter(tracker.tracks))
    result=tracker.update(1.4,[(2.,0.,.2)],[7])
    assert not result['obstacles'] and result['tentative_discarded_ids']==[ident]
    assert not tracker.lost_tracks and result['occlusion_count']==0


def test_confirmed_lost_posterior_restore_does_not_repeat_birth_confirmation():
    tracker=LidarTracks(max_coast_age=.5)
    first=seed(tracker,1.,[(2.,0.,.2)],[7])
    tracker.update(1.6,[],[])
    returned=tracker.update(1.7,[(2.,0.,.2)],[7])
    assert returned['obstacles'][0]['id']==first['obstacles'][0]['id']
    assert returned['obstacles'][0]['status']=='active' and returned['tentative_count']==0
