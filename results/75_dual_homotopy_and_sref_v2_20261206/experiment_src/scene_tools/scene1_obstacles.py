#!/usr/bin/env python3
"""Spawn/map-audit the bounded scene1 cylinder trajectories."""
import argparse
import json,hashlib
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from scene1_geometry import models, position, validate_geometry


class Driver(Node):
    def __init__(self, scene, variation=None):
        super().__init__('scene1_obstacle_driver', parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.scene,self.start,self.pending,self.failed=scene,None,{},None
        self.variation=variation
        self.spawn=self.create_client(SpawnEntity,'/spawn_entity')
        self.move=self.create_client(SetEntityState,'/gazebo/set_entity_state')
        self.create_timer(.05,self.tick)

    def tick(self):
        if self.start is None:return
        elapsed=max(0.,self.get_clock().now().nanoseconds*1e-9-self.start)
        for name in models(self.scene):
            if name=='r3_static':continue
            previous=self.pending.get(name)
            if previous is not None:
                if not previous.done():continue
                if previous.exception() or not previous.result().success:
                    self.failed='Gazebo rejected trajectory update';return
            req=SetEntityState.Request();req.state.name=name;req.state.reference_frame='world'
            req.state.pose.position.x,req.state.pose.position.y=position(self.scene,name,elapsed,self.variation)
            req.state.pose.position.z=.5;req.state.pose.orientation.w=1.
            self.pending[name]=self.move.call_async(req)


def main():
    p=argparse.ArgumentParser();p.add_argument('--scene',choices=('crossing','dual','mixed','occlusion'),required=True)
    p.add_argument('--trial-spec',type=Path,required=True)
    args=p.parse_args();root=Path(__file__).resolve().parents[4]
    spec=json.loads(args.trial_spec.read_text());assert spec['scenario']==args.scene
    variation=spec['variation']
    validate_geometry(root/'sa_srm_mpc_gazebo/maps/scene1.txt')
    sdf=(root/'sa_srm_mpc_ros/models/dynamic_cylinder.sdf').read_text()
    rclpy.init();node=Driver(args.scene,variation)
    node.get_logger().info('Frozen scene spec SHA256: '+hashlib.sha256(args.trial_spec.read_bytes()).hexdigest())
    try:
        if not node.spawn.wait_for_service(timeout_sec=25) or not node.move.wait_for_service(timeout_sec=25):
            raise RuntimeError('Gazebo services unavailable')
        for name in models(args.scene):
            req=SpawnEntity.Request();req.name=name;req.reference_frame='world'
            req.xml=sdf.format(name=name,radius=.2,height=1.,rgba='0.9 0.45 0.05 1' if name=='r3_static' else '0.12 0.42 0.95 1')
            req.initial_pose.position.x,req.initial_pose.position.y=position(args.scene,name,0.,variation)
            req.initial_pose.position.z=.5;req.initial_pose.orientation.w=1.
            future=node.spawn.call_async(req)
            while rclpy.ok() and not future.done():rclpy.spin_once(node,timeout_sec=.1)
            if not future.result().success:raise RuntimeError(future.result().status_message)
        node.start=node.get_clock().now().nanoseconds*1e-9
        while rclpy.ok() and not node.failed:rclpy.spin_once(node,timeout_sec=.1)
        if node.failed:raise RuntimeError(node.failed)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
