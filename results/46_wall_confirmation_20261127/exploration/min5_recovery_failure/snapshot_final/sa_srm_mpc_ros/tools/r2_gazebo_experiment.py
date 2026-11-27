#!/usr/bin/env python3
"""Standalone, isolated Gazebo experiment: one scripted cylinder; JSONL plus metrics."""
import argparse
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from sa_srm_mpc_ros.obstacle_prediction_node import PredictionNode

SDF = '''<sdf version="1.6"><model name="dynamic_cylinder_00"><static>true</static><link name="body"><visual name="v"><geometry><cylinder><radius>0.2</radius><length>1</length></cylinder></geometry></visual></link></model></sdf>'''

class Driver(Node):
    def __init__(self):
        super().__init__('r2_test_driver', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.move = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.start = None
        self.pending = None
        self.create_timer(.05, self.tick)
    def tick(self):
        if self.start is None or (self.pending is not None and not self.pending.done()):
            return
        elapsed = max(0., self.get_clock().now().nanoseconds*1e-9-self.start)
        # CV for 8s, instantaneous speed change, then a constant-speed loss interval.
        x = .4*min(elapsed, 8.) + .8*max(0., elapsed-8.)
        req = SetEntityState.Request(); req.state.name = 'dynamic_cylinder_00'
        req.state.reference_frame = 'world'; req.state.pose.position.x = x
        req.state.pose.position.z = .5; req.state.pose.orientation.w = 1.
        self.pending = self.move.call_async(req)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--root', required=True); parser.add_argument('--output', required=True)
    args = parser.parse_args(); out = Path(args.output); out.mkdir(parents=True, exist_ok=True)
    rclpy.init(); driver = Driver(); executor = SingleThreadedExecutor(); executor.add_node(driver)
    try:
        if not driver.spawn.wait_for_service(timeout_sec=20) or not driver.move.wait_for_service(timeout_sec=20):
            raise RuntimeError('Gazebo services unavailable')
        req = SpawnEntity.Request(); req.name = 'dynamic_cylinder_00'; req.xml = SDF; req.reference_frame = 'world'
        req.initial_pose.position.z = .5; req.initial_pose.orientation.w = 1.
        future = driver.spawn.call_async(req)
        while not future.done(): executor.spin_once(timeout_sec=.1)
        if not future.result().success: raise RuntimeError(future.result().status_message)
        while driver.get_clock().now().nanoseconds == 0: executor.spin_once(timeout_sec=.1)
        driver.start = driver.get_clock().now().nanoseconds*1e-9
        start = driver.start
        overrides = [Parameter('use_sim_time', value=True), Parameter('stage2_root', value=args.root),
                     Parameter('trace_path', value=str(out / 'trace.jsonl')),
                     Parameter('loss_start', value=start+17.), Parameter('loss_end', value=start+18.)]
        predictor = PredictionNode(parameter_overrides=overrides); executor.add_node(predictor)
        deadline = time.monotonic()+120
        while rclpy.ok() and driver.get_clock().now().nanoseconds*1e-9 < start+25 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        predictor.destroy_node()
        rows = [json.loads(line) for line in (out/'trace.jsonl').read_text().splitlines()]
        if not rows: raise RuntimeError('no observations received')
        t = np.array([r['stamp'] for r in rows]); truth = np.array([r['truth'] for r in rows]); estimate = np.array([r['mean'][:2] for r in rows])
        stats = {}
        for label, lo, hi in [('constant', 3., 8.), ('constant_pure_2s', 3., 6.), ('speed_change', 8., 16.), ('loss', 17., 18.)]:
            ids = [i for i in range(len(rows)) if start+lo <= t[i] < start+hi]
            if not ids: raise RuntimeError('missing scenario samples: '+label)
            errors = []
            for i in ids:
                target = t[i]+2.
                if target <= t[-1]:
                    xy = np.array([np.interp(target, t, truth[:,j]) for j in range(2)])
                    errors.append(np.linalg.norm(np.array(rows[i]['forecast'][-1])-xy))
            obs = [np.linalg.norm(np.array(rows[i]['observation'])-truth[i]) for i in ids if rows[i]['observation'] is not None]
            stats[label] = {'samples': len(ids), 'lost_samples': sum(rows[i]['lost'] for i in ids),
                'position_rmse_m': float(np.sqrt(np.mean(np.sum((estimate[ids]-truth[ids])**2, axis=1)))),
                'observation_rmse_m': float(np.sqrt(np.mean(np.square(obs)))) if obs else None,
                'forecast_2s_rmse_m': float(np.sqrt(np.mean(np.square(errors)))) if errors else None,
                'forecast_samples': len(errors)}
        stats['timing'] = {'start': start, 'samples': len(rows), 'end': float(t[-1]), 'mean_period': float(np.mean(np.diff(t)))}
        (out/'metrics.json').write_text(json.dumps(stats, indent=2)+'\n'); print(json.dumps(stats, indent=2))
    finally:
        driver.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__': main()
