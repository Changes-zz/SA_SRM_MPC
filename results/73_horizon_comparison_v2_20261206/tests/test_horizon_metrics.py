import numpy as np
from horizon_metrics import cpa, front

def test_exact_piecewise_linear_cpa():
 t=np.arange(0.,2.01,.2)
 robot=(t,np.column_stack((t-1.03,np.zeros_like(t))))
 obs=(t,np.column_stack((np.zeros_like(t),np.ones_like(t))))
 assert np.allclose(cpa(robot,obs,0.,2.),(1.03,.5))

def test_crossing_plane_and_rear_yield():
 recording=[]
 for t in np.arange(0.,2.01,.1):
  recording.append({'type':'odom','stamp':float(t),'position':[0.,t-1.],'velocity':[0.,1.]})
  recording.append({'type':'truth','id':'r3_a','stamp':float(t),'frame':'world','position':[t-0.5,0.]})
 m={'execution_start_ros':0.,'execution_end_ros':2.}
 got=front(recording,m,'crossing')
 assert got['cross_side']=='rear' and abs(got['t_cross_ros']-1.)<1e-12
 assert abs(got['s_cross_m']+.5)<1e-12
 assert got['yield_duration_s']==0.

def test_low_obstacle_speed_is_not_assigned_a_side():
 recording=[]
 for t in np.arange(0.,2.01,.1):
  recording.extend([{'type':'odom','stamp':float(t),'position':[0.,t-1.],'velocity':[0.,1.]},
                    {'type':'truth','id':'r3_a','stamp':float(t),'frame':'world','position':[.5,0.]}])
 got=front(recording,{'execution_start_ros':0.,'execution_end_ros':2.},'crossing')
 assert got['cross_side']=='turning_near_zero_v' and got['cpa_side']=='indeterminate'
