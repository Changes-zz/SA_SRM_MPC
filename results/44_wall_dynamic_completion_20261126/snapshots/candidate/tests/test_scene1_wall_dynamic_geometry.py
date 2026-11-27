from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys

import numpy as np

TOOLS=Path(__file__).resolve().parents[1]/'sa_srm_mpc_ros/tools'
sys.path.insert(0,str(TOOLS))
from scene1_geometry import models, position, validate_geometry
from evaluate_wall_smoke import occupied_boxes, segment_box_distance
from evaluate_wall_dynamic import wall_blocks

MAP=TOOLS.parents[1]/'sa_srm_mpc_gazebo/maps/scene1.txt'


def test_whole_paths_leave_room_for_half_metre_wall_discs():
    gaps=validate_geometry(MAP)
    assert set(gaps)=={'crossing','dual','mixed','occlusion'}
    assert min(gaps.values()) >= .55


def test_occlusion_trajectory_really_emerges_from_behind_solid_map_wall():
    boxes=occupied_boxes(np.loadtxt(MAP,dtype=int))
    sensor=(0.,-1.)
    hidden=position('occlusion','r3_a',0.)
    visible=position('occlusion','r3_a',np.pi*.6/.45)
    assert any(segment_box_distance(sensor,hidden,b)==0 for b in boxes)
    assert all(segment_box_distance(sensor,visible,b)>0 for b in boxes)
    # Neither trajectory endpoint is inside a wall; motion goes above its arm.
    assert all(segment_box_distance(p,p,b)>.7 for p in (hidden,visible) for b in boxes)


def test_all_cylinder_centres_stay_in_map_free_cells_over_many_periods():
    rows=np.loadtxt(MAP,dtype=int)
    for scene in ('crossing','dual','mixed','occlusion'):
        for name in models(scene):
            for t in np.linspace(0,240,241):
                x,y=position(scene,name,float(t))
                assert rows[int(np.floor(15-y)),int(np.floor(x+15))]==0


def test_vectorized_visibility_catches_vertical_horizontal_and_corner_crossings():
    boxes=np.array([[0.,0.,1.,1.]])
    assert wall_blocks((-1.,.5),(2.,.5),boxes)
    assert wall_blocks((.5,-1.),(.5,2.),boxes)
    assert wall_blocks((-1.,-1.),(2.,2.),boxes)
    assert not wall_blocks((-1.,2.),(2.,2.),boxes)
    assert not wall_blocks((-1.,-1.),(-1.,2.),boxes)


def test_patrol_reversals_have_bounded_speed_and_acceleration():
    for scene,speed,acceleration in [('crossing',.25,.25**2/1.45),('occlusion',.45,.35)]:
        t=np.linspace(.01,90.,9000);dt=t[1]-t[0]
        xy=np.array([position(scene,'r3_a',float(v)) for v in t])
        velocity=np.diff(xy,axis=0)/dt
        assert np.max(np.linalg.norm(velocity,axis=1))<=speed+1e-6
        assert np.max(np.linalg.norm(np.diff(velocity,axis=0)/dt,axis=1))<=acceleration+1e-6
