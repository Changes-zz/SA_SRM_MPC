from sa_srm_mpc_ros.lidar_scene_policy import select_scene_obstacles, scene_visibility_complete, wall_supported_circle_indices
from sa_srm_mpc_ros.lidar_scene_policy import dynamic_supported_static_indices
from sa_srm_mpc_ros.lidar_scene_policy import refine_fragmented_circles
import numpy as np


def test_recorded_fragmented_arc_refit_encloses_old_disc_and_all_scan_endpoints():
    circle = [-.7189413513, 1.2136049173, .199319727]
    fragments = [((-.5251292631, 1.3666005166), (-.4655178584, 1.2514749052)),
                 ((-.4690625274, 1.1312318416), (-.5384381039, 1.0386392811))]
    wall = ((-2., .5), (-2., -2.7))
    result = refine_fragmented_circles([circle], fragments+[wall], [.05])[0]
    np.testing.assert_allclose(result[:2], [-.678, 1.207], atol=.002)
    assert .27 < result[2] < .28
    assert np.linalg.norm(np.array(result[:2])-circle[:2])+circle[2] <= result[2]+1e-12
    assert np.all(np.linalg.norm(np.array(fragments)-result[:2], axis=2) <= result[2]-.05+1e-10)
    track = dict(mean=[*result[:2], .2, 0.], radius=result[2], status='active', last_observation_stamp=2.)
    assert dynamic_supported_static_indices([], fragments+[wall], [track], 2.) == ([], [0, 1])
    shuffled = refine_fragmented_circles([circle], fragments[::-1]+[wall], [.05])[0]
    np.testing.assert_array_equal(result, shuffled)


def test_single_or_parallel_wall_fragments_cannot_refit_a_circle():
    circle = [1., 0., .2]
    one = [((1.2, -.2), (1.2, .2))]
    parallel = [((1.2, -.12), (1.2, .12)), ((1.25, -.1), (1.25, .1))]
    long_walls = [((1.2, -.5), (1.2, .5)), ((.8, -.5), (.8, .5))]
    for segments in [one, parallel, long_walls]:
        assert refine_fragmented_circles([circle], segments, [.05]) == [tuple(circle)]


def test_fragment_refit_rejects_unstable_near_collinear_or_distant_ring():
    circle = [0., 0., .2]
    fragments = [((.25, -.04), (.25, .01)), ((.25, .02), (.26, .08))]
    assert refine_fragmented_circles([circle], fragments, [.05]) == [tuple(circle)]
    far = [((2., .1), (2.1, .2)), ((2.2, .1), (2.3, .0))]
    assert refine_fragmented_circles([circle], far, [.05]) == [tuple(circle)]


def test_dynamic_duplicate_requires_containment_and_fresh_moving_track():
    track = {'mean': [1., 0., .24, 0.], 'radius': .2, 'status': 'active', 'last_observation_stamp': 2.}
    circles = [[1., 0., .18], [1.2, 0., .18], [1., .4, .2]]
    segments = [((.9, -.1), (1.1, .1)), ((1., -.5), (1., .5)),
                ((1.2, -.2), (1.2, .2)), ((1., .4), (1.1, .4))]
    assert dynamic_supported_static_indices(circles, segments, [track], 2.) == ([0], [0])
    for changes in ({'status': 'coasting'}, {'status': 'tentative'},
                    {'last_observation_stamp': 1.9}, {'mean': [1., 0., .01, 0.]}):
        assert dynamic_supported_static_indices(circles, segments, [{**track, **changes}], 2.) == ([], [])


def test_dual_recorded_short_chord_is_covered_by_dynamic_not_a_static_wall():
    # Raw scan geometry at t=26.062 from the failed condensed-only pilot.
    track = {'mean': [.067, 3.313, -.25, 0.], 'radius': .237, 'status': 'active',
             'last_observation_stamp': 26.062}
    segments = [((.115273, 3.090969), (-.030949, 3.218973)),
                ((-2.004668, 1.975658), (-1.996482, -.296924))]
    assert dynamic_supported_static_indices([], segments, [track], 26.062) == ([], [0])


def test_topk_prefers_approach_and_flags_truncation():
    obs=[{'id':str(i),'mean':[x,0,v,0]} for i,(x,v) in enumerate([(1,-1),(-2,-.2),(-3,-.1),(-4,-.1),(-5,-.1)])]
    static=[[.1*i, 1., .2] for i in range(13)]
    dyn,st,truncated=select_scene_obstacles(obs,static,(0,0),(0,0),(1,0),6,4,12)
    assert truncated and len(dyn)==4 and dyn[0]['id']=='0' and len(st)==12


def test_outside_roi_flags_incomplete_selection():
    dyn,st,truncated=select_scene_obstacles([{'id':'outside','mean':[7,0,0,0]}],[],(0,0),(0,0),(1,0),6,4,12)
    assert truncated and dyn==[] and st==[]


def test_distant_wall_does_not_hide_approaching_dynamic_at_five_metres():
    obstacle={'id':'approaching','mean':[5.,0.,-1.,0.],'status':'active'}
    dyn,static,truncated=select_scene_obstacles([obstacle],[[1.,1.,.5],[4.,1.,.5]],
        (0,0),(0,0),(1,0),6.,4,16,static_roi_radius=2.3)
    assert dyn == [obstacle] and static == [[1.,1.,.5]] and not truncated
    assert scene_visibility_complete(True,dyn,truncated)


def test_local_static_capacity_and_dynamic_capacity_still_restrict_visibility():
    dyn,static,truncated=select_scene_obstacles([],[[1.,0.,.5]]*17,
        (0,0),(0,0),(1,0),6.,4,16,static_roi_radius=2.3)
    assert len(static)==16 and truncated
    assert not scene_visibility_complete(True,dyn,truncated)
    obstacles=[{'id':str(i),'mean':[3.,i*.1,-1.,0.],'status':'active'} for i in range(5)]
    dyn,_,truncated=select_scene_obstacles(obstacles,[],(0,0),(0,0),(1,0),6.,4,16,static_roi_radius=2.3)
    assert len(dyn)==4 and truncated


def test_coasting_and_unresolved_lost_targets_restrict_then_recover():
    coast=[{'status':'coasting'}]
    assert not scene_visibility_complete(True,coast,False)
    assert not scene_visibility_complete(False,[],False)
    assert not scene_visibility_complete(True,[],False,ignored_segments=True)
    assert scene_visibility_complete(True,[{'status':'active'}],False)


def test_observed_wall_backside_fit_becomes_static_but_front_cylinder_does_not():
    wall=[((3.,1.),(3.,5.))]
    circles=[(3.1,3.,.25),(2.8,3.,.25),(3.1,7.,.25)]
    assert wall_supported_circle_indices(circles,wall,(0.,0.))==[0]


def test_short_obstacle_chord_cannot_itself_establish_a_wall():
    assert wall_supported_circle_indices([(1.,1.,.25)],[((.9,1.),(1.1,1.))],(0.,0.))==[]


def test_short_wall_face_explains_corner_disc_without_using_infinite_extension():
    wall=[((3.05,-4.),(3.95,-4.))]
    assert wall_supported_circle_indices([(3.16,-4.27,.36),(3.16,-3.73,.36),(2.,-4.27,.36)],wall,(0.,0.))==[0]
