#!/usr/bin/env python3
"""No-robot Gazebo trajectory, three measurement seeds, paired fixed-Q replay."""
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
from sa_srm_mpc_ros.obstacle_prediction_node import PredictionNode

SDF='<sdf version="1.6"><model name="r2_obstacle"><static>true</static><link name="body"><visual name="v"><geometry><cylinder><radius>0.2</radius><length>1</length></cylinder></geometry></visual></link></model></sdf>'

class Driver(Node):
    def __init__(self):
        super().__init__('r2_q_test_driver',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.spawn=self.create_client(SpawnEntity,'/spawn_entity');self.move=self.create_client(SetEntityState,'/gazebo/set_entity_state')
        self.start=None;self.pending=None;self.error=None;self.create_timer(.05,self.tick)
    def tick(self):
        if self.start is None:return
        if self.pending is not None:
            if not self.pending.done():return
            if self.pending.exception() or not self.pending.result().success:self.error='set state failed';return
        t=max(0.,self.get_clock().now().nanoseconds*1e-9-self.start)
        if t<=8:x=.4*t
        elif t<=14:x=3.2+.8*(t-8)
        elif t<=18:x=8.+.8*(t-14)-.075*(t-14)**2
        elif t<=22:x=10.+.2*(t-18)
        elif t<=26:x=10.8+.2*(t-22)+.075*(t-22)**2
        else:x=12.8+.8*(t-26)
        req=SetEntityState.Request();req.state.name='r2_obstacle';req.state.reference_frame='world'
        req.state.pose.position.x=x;req.state.pose.position.z=.5;req.state.pose.orientation.w=1.
        self.pending=self.move.call_async(req)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',required=True);parser.add_argument('--output',required=True);parser.add_argument('--stamped',action='store_true');parser.add_argument('--observation-std',type=float,default=.15);a=parser.parse_args()
    out=Path(a.output);out.mkdir(parents=True,exist_ok=False);rclpy.init();driver=Driver();ex=SingleThreadedExecutor();ex.add_node(driver);nodes=[]
    try:
        if not driver.spawn.wait_for_service(timeout_sec=20) or not driver.move.wait_for_service(timeout_sec=20):raise RuntimeError('Gazebo services unavailable')
        req=SpawnEntity.Request();req.name='r2_obstacle';req.xml=SDF;req.reference_frame='world';req.initial_pose.position.z=.5;req.initial_pose.orientation.w=1.
        future=driver.spawn.call_async(req)
        while not future.done():ex.spin_once(timeout_sec=.1)
        if not future.result().success:raise RuntimeError(future.result().status_message)
        while driver.get_clock().now().nanoseconds==0:ex.spin_once(timeout_sec=.1)
        start=driver.get_clock().now().nanoseconds*1e-9;driver.start=start
        for seed in (17,42,73):
            params=[Parameter('use_sim_time',value=True),Parameter('stage2_root',value=a.root),Parameter('model_name',value='r2_obstacle'),
                    Parameter('seed',value=seed),Parameter('observation_std',value=a.observation_std),Parameter('trace_path',value=str(out/f'raw_seed_{seed}.jsonl'))]
            if a.stamped:
                params.append(Parameter('observation_topic',value='/sa_srm_mpc/observations/r2_obstacle'))
            node=PredictionNode(parameter_overrides=params,node_name=f'r2_seed_{seed}');nodes.append(node);ex.add_node(node)
        deadline=time.monotonic()+120
        while rclpy.ok() and driver.get_clock().now().nanoseconds*1e-9<start+34 and time.monotonic()<deadline and not driver.error:ex.spin_once(timeout_sec=.1)
        if driver.error or driver.get_clock().now().nanoseconds*1e-9<start+34:raise RuntimeError(driver.error or 'sim timeout')
        for node in nodes:node.destroy_node()
        nodes=[]
        # This root is already inserted by PredictionNode. Each replay sees identical positions and stamps.
        from sa_srm_mpc_ros.obstacle_tracking import ObstacleTracking
        result={'start':start,'observation_std':a.observation_std,'velocity_reference':('centred 0.5 s difference of recorded Gazebo positions; timestamps are Gazebo source time' if a.stamped else 'centred 0.5 s difference of recorded Gazebo positions; position timestamps are receive-time approximations'),'runs':{}}
        for seed in (17,42,73):
            rows=[json.loads(line) for line in (out/f'raw_seed_{seed}.jsonl').read_text().splitlines()]
            t=np.array([r['stamp'] for r in rows]);truth=np.array([r['truth'] for r in rows]);obs=np.array([r['observation'] for r in rows]);
            if len(rows)<200 or any(r['observation'] is None for r in rows):raise RuntimeError('missing observations')
            interval=np.diff(t);result['runs'][str(seed)]={'samples':len(rows),'dt_mean':float(np.mean(interval)),'dt_max':float(np.max(interval)),'q':{}}
            for sigma in (.05,.1,.2):
                tr=ObstacleTracking(acceleration_std=sigma,measurement_std=a.observation_std);means=[];forecasts=[]
                for timestamp,z in zip(t,obs):
                    m,_,f=tr.step(float(timestamp),z);means.append(m);forecasts.append(f['mean_positions'][[4,9,14,19]])
                means=np.array(means);forecasts=np.array(forecasts)
                if sigma==.05:
                    node_means=np.array([r['mean'] for r in rows]);result['runs'][str(seed)]['node_replay_max_delta']=float(np.max(np.abs(node_means-means)))
                stats={}
                for label,lo,hi in [('constant',3,6),('step',8,12),('decel',14,18),('accel',22,26)]:
                    ids=np.flatnonzero((t>=start+lo)&(t<start+hi));
                    if not len(ids):raise RuntimeError('missing window '+label)
                    reference_v=np.stack([(np.interp(t[ids]+.25,t,truth[:,j])-np.interp(t[ids]-.25,t,truth[:,j]))/.5 for j in range(2)],axis=1)
                    norm=lambda a:np.linalg.norm(a,axis=1)
                    rms=lambda a:float(np.sqrt(np.mean(np.square(a))))
                    pos=norm(means[ids,:2]-truth[ids]);vel=norm(means[ids,2:]-reference_v)
                    item={'samples':len(ids),'position_rmse_m':rms(pos),'velocity_rmse_mps':rms(vel),'position_p95_m':float(np.quantile(pos,.95)),
                          'velocity_p95_mps':float(np.quantile(vel,.95)),'forecast_rmse_m':{},'forecast_p95_m':{}}
                    for j,h in enumerate((.5,1.,1.5,2.)):
                        future=np.stack([np.interp(t[ids]+h,t,truth[:,k]) for k in range(2)],axis=1)
                        error=norm(forecasts[ids,j]-future);item['forecast_rmse_m'][str(h)]=rms(error);item['forecast_p95_m'][str(h)]=float(np.quantile(error,.95))
                    stats[label]=item
                for label,begin,end in [('step',8.,14.),('decel',18.,22.),('accel',26.,33.)]:
                    ref=np.stack([(np.interp(t+.25,t,truth[:,j])-np.interp(t-.25,t,truth[:,j]))/.5 for j in range(2)],axis=1)
                    ok=np.abs(means[:,2]-ref[:,0])<=.08
                    candidates=np.flatnonzero((t>=start+begin)&(t<=start+end-1.25))
                    hit=next((i for i in candidates if i+10<len(t) and t[i+10]-t[i]>=.99 and ok[i:i+11].all()),None)
                    stats[label]['settling_s']=None if hit is None else float(t[hit]-(start+begin))
                    stats[label]['settling_censored']=hit is None
                result['runs'][str(seed)]['q'][str(sigma)]=stats
        (out/'metrics.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    finally:
        for node in nodes:node.destroy_node()
        driver.destroy_node()
        if rclpy.ok():rclpy.try_shutdown()
if __name__=='__main__':main()
