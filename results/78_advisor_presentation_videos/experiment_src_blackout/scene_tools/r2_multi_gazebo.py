#!/usr/bin/env python3
"""Two known-ID Gazebo tracks plus a three-second injected observation loss."""
import argparse
import json
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from std_msgs.msg import String
from nav_msgs.msg import Path as RosPath
from sa_srm_mpc_ros.obstacle_prediction_node import PredictionNode

SDF='<sdf version="1.6"><model name="cylinder"><static>true</static><link name="body"><visual name="visual"><geometry><cylinder><radius>0.2</radius><length>1</length></cylinder></geometry></visual></link></model></sdf>'

class Driver(Node):
    def __init__(self, crossing=False):
        super().__init__('r2_multi_driver', parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.spawn=self.create_client(SpawnEntity,'/spawn_entity'); self.move=self.create_client(SetEntityState,'/gazebo/set_entity_state')
        self.start=None; self.pending={}; self.errors=[]; self.crossing=crossing; self.create_timer(.05,self.tick)
        self.statuses={name:[] for name in ('r2_a','r2_b')}; self.paths={name:[] for name in ('r2_a','r2_b')}
        for name in ('r2_a','r2_b'):
            self.create_subscription(String, '/obstacle_prediction_'+name+'/status', lambda msg,n=name:self.statuses[n].append(json.loads(msg.data)), 10)
            self.create_subscription(RosPath, '/obstacle_prediction_'+name+'/trajectory', lambda msg,n=name:self.paths[n].append(msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9), 10)
    def tick(self):
        if self.start is None: return
        t=max(0.,self.get_clock().now().nanoseconds*1e-9-self.start)
        trajectories = ([('r2_a',2.5,-1.8+.3*t),('r2_b',3.5,1.8-.3*t)] if self.crossing else
                        [('r2_a',.4*t,0.),('r2_b',6.-.4*t,.4)])
        for name,x,y in trajectories:
            old=self.pending.get(name)
            if old is not None:
                if not old.done(): continue
                if old.exception() or not old.result().success: self.errors.append(name)
            request=SetEntityState.Request(); request.state.name=name;request.state.reference_frame='world'
            request.state.pose.position.x=x;request.state.pose.position.y=y;request.state.pose.position.z=.5;request.state.pose.orientation.w=1.
            self.pending[name]=self.move.call_async(request)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',required=True);parser.add_argument('--output',required=True);parser.add_argument('--seed',type=int,default=20261028);parser.add_argument('--crossing',action='store_true'); a=parser.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False)
    rclpy.init();driver=Driver(crossing=a.crossing);executor=SingleThreadedExecutor();executor.add_node(driver);predictors=[]
    try:
        if not driver.spawn.wait_for_service(timeout_sec=20) or not driver.move.wait_for_service(timeout_sec=20): raise RuntimeError('Gazebo services unavailable')
        for name in ('r2_a','r2_b'):
            req=SpawnEntity.Request();req.name=name;req.xml=SDF;req.reference_frame='world';req.initial_pose.position.z=.5
            req.initial_pose.position.x=(3.5 if name=='r2_b' else 2.5) if a.crossing else (6. if name=='r2_b' else 0.)
            req.initial_pose.position.y=(1.8 if name=='r2_b' else -1.8) if a.crossing else (.4 if name=='r2_b' else 0.)
            req.initial_pose.orientation.w=1.
            future=driver.spawn.call_async(req)
            while not future.done(): executor.spin_once(timeout_sec=.1)
            if not future.result().success: raise RuntimeError(future.result().status_message)
        while driver.get_clock().now().nanoseconds==0: executor.spin_once(timeout_sec=.1)
        start=driver.get_clock().now().nanoseconds*1e-9; driver.start=start
        for index,name in enumerate(('r2_a','r2_b')):
            overrides=[Parameter('use_sim_time',value=True),Parameter('stage2_root',value=a.root),Parameter('model_name',value=name),
                Parameter('seed',value=a.seed+index),Parameter('trace_path',value=str(out/(name+'.jsonl')))]
            if index==1: overrides.extend([Parameter('loss_start',value=start+7.),Parameter('loss_end',value=start+10.)])
            node=PredictionNode(parameter_overrides=overrides,node_name='obstacle_prediction_'+name);predictors.append(node);executor.add_node(node)
        deadline=time.monotonic()+100
        while driver.get_clock().now().nanoseconds*1e-9 < start+18 and time.monotonic()<deadline and not driver.errors:
            executor.spin_once(timeout_sec=.1)
        for _ in range(10): executor.spin_once(timeout_sec=.02)
        for node in predictors: node.destroy_node()
        predictors=[]
        if driver.errors: raise RuntimeError('Gazebo rejected model movement: '+str(driver.errors))
        result={}
        for name in ('r2_a','r2_b'):
            rows=[json.loads(line) for line in (out/(name+'.jsonl')).read_text().splitlines()]
            if not rows: raise RuntimeError('missing trace for '+name)
            ts=np.array([r['stamp'] for r in rows]); truth=np.array([r['truth'] for r in rows]);
            valid=np.array([r.get('valid', r['mean'] is not None) for r in rows]); est=np.array([r['mean'][:2] if r['mean'] is not None else [np.nan,np.nan] for r in rows])
            ids=np.flatnonzero((ts>=start+3)&(ts<start+7)&valid); distances=np.linalg.norm(est[ids]-truth[ids],axis=1)
            if not len(ids): raise RuntimeError('no pre-loss estimates')
            forecast=[]
            for i in ids:
                if ts[i]+2 <= ts[-1]:
                    target=np.array([np.interp(ts[i]+2,ts,truth[:,j]) for j in range(2)])
                    forecast.append(np.linalg.norm(np.array(rows[i]['forecast'][-1])-target))
            states={round(s['stamp'],6):s for s in driver.statuses[name]}
            paths=[round(t,6) for t in driver.paths[name]]
            invalid_paths=[t for t in paths if t not in states or not states[t]['valid']]
            if not paths or invalid_paths: raise RuntimeError('missing status or published invalid path for '+name)
            result[name]={'status_messages':len(states),'trajectory_messages':len(paths),'invalid_published_paths':len(invalid_paths),'samples':len(rows),'pre_loss_position_rmse_m':float(np.sqrt(np.mean(distances**2))),
                          'pre_loss_forecast_2s_rmse_m':float(np.sqrt(np.mean(np.square(forecast)))),
                          'loss_samples_recorded':sum(r['lost'] for r in rows), 'invalid_samples':sum(not r.get('valid',True) for r in rows),
                          'max_output_gap_s':float(np.max(np.diff(ts[valid])))}
            if name=='r2_b':
                after=np.flatnonzero((ts>=start+10)&(ts<start+13)&valid)
                if not len(after): raise RuntimeError('no recovery estimates')
                result[name]['recovery_position_rmse_m']=float(np.sqrt(np.mean(np.sum((est[after]-truth[after])**2,axis=1))))
                result[name]['recovery_samples']=len(after)
        result['start']=start;result['seed']=a.seed; (out/'metrics.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    finally:
        for node in predictors:node.destroy_node()
        driver.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
