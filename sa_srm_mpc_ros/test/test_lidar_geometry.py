from types import SimpleNamespace as N
import math
import pytest
pytest.importorskip('rclpy')
pytest.importorskip('obstacle_detector.msg')
from sa_srm_mpc_ros.lidar_obstacle_bridge import discretize_segments, transformed_point


def point(x,y,z=0.): return N(x=x,y=y,z=z)


def test_discs_cover_line_and_degenerate_line():
    line = N(first_point=point(0.,0.),last_point=point(1.,0.))
    discs = discretize_segments([line], .25)
    assert len(discs)==5 and discs[0]==[0.,0.,.125] and discs[-1]==[1.,0.,.125]
    assert discretize_segments([N(first_point=point(1.,2.),last_point=point(1.,2.))],.25)
    with pytest.raises(ValueError): discretize_segments([line],0.)


def test_transform_uses_full_rotation_and_rejects_nan():
    q=N(x=0.,y=0.,z=math.sqrt(.5),w=math.sqrt(.5)); t=point(2.,3.,.5)
    tf=N(transform=N(translation=t,rotation=q))
    assert transformed_point(point(1.,0.),tf)==pytest.approx((2.,4.,.5))
    with pytest.raises(ValueError): transformed_point(point(float('nan'),0.),tf)


def test_static_classification_and_risk_priority():
    import numpy as np
    from sa_srm_mpc_ros.lidar_scene_policy import StaticClassifier, threat_score
    still={'id':'s','stamp':1.0,'status':'active','mean':[1.,1.,0.,0.], 'radius':.2,
           'covariance':(np.eye(4)*1e-6).tolist()}
    classifier=StaticClassifier(window=3, min_active_frames=3, enter_duration=.2)
    assert classifier.update([still])[0]
    still['stamp']=1.1; classifier.update([still]); still['stamp']=1.2; dynamic,static=classifier.update([still])
    assert not dynamic and static[0][2]>.2
    approaching={'mean':[2.,0.,-1.,0.]}
    departing={'mean':[-1.,0.,-1.,0.]}
    assert threat_score(approaching,(0.,0.)) < threat_score(departing,(0.,0.))


def test_free_scan_requires_clear_beams_and_range():
    from sa_srm_mpc_ros.lidar_scene_policy import scan_clears_point
    tf=N(transform=N(translation=point(0,0),rotation=N(x=0,y=0,z=0,w=1)))
    scan=N(ranges=[float('inf')]*181,angle_increment=math.pi/180,angle_min=-math.pi/2,range_min=.3,range_max=10.)
    assert scan_clears_point(scan,(2.,0.),tf)
    scan.ranges[90]=1.
    assert not scan_clears_point(scan,(2.,0.),tf)
    scan.ranges[90]=float('nan')
    assert not scan_clears_point(scan,(2.,0.),tf)
