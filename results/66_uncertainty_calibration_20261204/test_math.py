#!/usr/bin/env python3
import unittest,numpy as np
from analyze import forecast,TAU,C90,K90,Truth,LidarTracks,transition_matrix,acceleration_process_covariance
class Gates(unittest.TestCase):
 def test_cv_vectorization(self):
  rng=np.random.default_rng(7);m=rng.normal(size=(5,4));x=rng.normal(size=(5,4,4));P=x@x.transpose(0,2,1)
  a,b=forecast(m,P,.4);F=transition_matrix(.1);Q=acceleration_process_covariance(.1,.4)
  for j in range(32):
   m=m@F.T;P=np.einsum('ij,njk,lk->nil',F,P,F)+Q
   np.testing.assert_allclose(a[:,j],m[:,:2],rtol=0,atol=1e-12);np.testing.assert_allclose(b[:,j],P[:,:2,:2],rtol=0,atol=1e-12)
 def test_truth_no_extrapolation_and_gap(self):
  tr=Truth([dict(type='truth',id='a',stamp=t,position=[t,0]) for t in [1.,1.1,1.2,2.]])
  p,v,ok=tr.at('a',np.array([.9,1.,1.05,1.2,1.5,2.1]));self.assertEqual(ok.tolist(),[False,True,True,True,False,False]);self.assertAlmostEqual(p[2,0],1.05);self.assertEqual(tr.match(.9,[]),([],0,0))
 def test_assignment_never_changes_measurements(self):
  tr=Truth([dict(type='truth',id='a',stamp=t,position=[0,0]) for t in [1.,1.1]])
  pts=np.array([[.01,0],[2.,0]]);before=pts.copy();pairs,fp,fn=tr.match(1.05,pts);self.assertEqual((len(pairs),fp,fn),(1,1,0));np.testing.assert_array_equal(pts,before)
 def test_horizon_does_not_change_posterior(self):
  a=LidarTracks(horizon=1,measurement_std=.03,acceleration_std=.1);b=LidarTracks(horizon=20,measurement_std=.03,acceleration_std=.1)
  for k in range(8):
   ra=a.update(1+k*.1,[(.1*k,.2,.2)]);rb=b.update(1+k*.1,[(.1*k,.2,.2)])
   for x,y in zip(ra['obstacles'],rb['obstacles']):np.testing.assert_array_equal(x['mean'],y['mean']);np.testing.assert_array_equal(x['covariance'],y['covariance'])
 def test_robot_source_time_alignment_matches_online(self):
  from sa_srm_mpc_ros.srm_shadow import align_prediction
  m=np.array([1.,2.,.2,-.1]);P=np.diag([.01,.01,.04,.04]);elapsed=.037
  d=dict(stamp=1.,valid_until=1.3,acceleration_std=.4,forecast_dt=.1,valid=True,frame='world',mean=m.tolist(),covariance=P.tolist())
  expected=align_prediction(d,1.+elapsed,dict(model=dict(dt=.1,horizon=32),filter=dict(acceleration_std=.4)))
  F=transition_matrix(elapsed);mu,co=forecast((F@m)[None],(F@P@F.T+acceleration_process_covariance(elapsed,.4))[None],.4)
  np.testing.assert_allclose(mu[0],expected['mean_states'][:,:2],atol=1e-12,rtol=0)
  np.testing.assert_allclose(co[0],expected['cov_states'][:,:2,:2],atol=1e-12,rtol=0)
 def test_circle_contains_ellipse(self):
  rng=np.random.default_rng(8)
  for _ in range(50):
   A=rng.normal(size=(2,2));P=A@A.T+.01*np.eye(2);e=rng.normal(size=2);self.assertLessEqual(np.dot(e,e)/np.linalg.eigvalsh(P)[-1],e@np.linalg.solve(P,e)+1e-10)
  self.assertAlmostEqual(K90,2.145966026289347,12)
if __name__=='__main__':unittest.main(verbosity=2)
