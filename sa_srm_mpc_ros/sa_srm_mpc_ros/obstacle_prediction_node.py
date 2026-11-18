"""Independent Gazebo ground-truth position adapter and Stage 2 predictor."""
import json
import math
import sys
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String


class PredictionNode(Node):
    def __init__(self, parameter_overrides=None, node_name='obstacle_prediction'):
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        defaults = {'stage2_root': '', 'model_name': 'dynamic_cylinder_00', 'observation_std': .15,
                    'acceleration_std': .05, 'sample_period': .1, 'horizon': 20,
                    'max_gap': 2., 'max_observation_age': .3, 'output_lifetime': .2, 'seed': 20261028, 'loss_start': -1., 'loss_end': -1., 'trace_path': ''}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value
        root = Path(p('stage2_root')).resolve()
        if not (root / 'prediction/obstacle_predictor.py').is_file():
            raise ValueError('stage2_root must point to the project root')
        sys.path.insert(0, str(root))
        from .obstacle_tracking import ObstacleTracking, prediction_validity
        self.prediction_validity = prediction_validity
        self.tracker = ObstacleTracking(p('sample_period'), p('horizon'), p('observation_std'), p('acceleration_std'), p('max_gap'))
        self.max_observation_age, self.output_lifetime = p('max_observation_age'), p('output_lifetime')
        if not all(math.isfinite(v) and v > 0 for v in (self.max_observation_age, self.output_lifetime)) or self.max_observation_age > p('max_gap'):
            raise ValueError('invalid prediction validity limits')
        self.name, self.std = p('model_name'), p('observation_std')
        self.period, self.loss_start, self.loss_end = p('sample_period'), p('loss_start'), p('loss_end')
        self.rng = np.random.default_rng(p('seed'))
        self.last_sample = None
        self.epoch = 0
        self.trace = open(p('trace_path'), 'w', buffering=1) if p('trace_path') else None
        self.estimate = self.create_publisher(Odometry, '~/estimate', 10)
        self.path = self.create_publisher(RosPath, '~/trajectory', 10)
        self.status = self.create_publisher(String, '~/status', 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.callback, 10)

    def callback(self, msg):
        # ModelStates has no header: reception simulation clock is an approximation.
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if t <= 0:
            return
        if self.last_sample is not None and t < self.last_sample - 1e-6:
            self.tracker.reset()
            self.last_sample = None
            self.epoch += 1
        if self.last_sample is not None and t < self.last_sample + self.period - 1e-6:
            return
        if self.name not in msg.name:
            return
        pos = msg.pose[msg.name.index(self.name)].position
        truth = np.array([pos.x, pos.y])
        if not np.isfinite(truth).all():
            return
        self.last_sample = t
        lost = self.loss_start <= t < self.loss_end
        observation = None if lost else truth + self.rng.normal(0., self.std, 2)
        result = self.tracker.step(t, observation)
        valid, mode, valid_until = self.prediction_validity(t, self.tracker.last_observation, result is not None,
                                                          self.max_observation_age, self.output_lifetime)
        status = {'id': self.name, 'frame': 'world', 'stamp': t, 'epoch': self.epoch,
                  'last_observation_stamp': self.tracker.last_observation, 'source_stamp': None,
                  'stamp_basis': 'ros_clock_at_model_states_receipt', 'valid': valid,
                  'mode': mode, 'valid_until': valid_until}
        self.status.publish(String(data=json.dumps(status)))
        if result is None:
            if self.trace:
                self.trace.write(json.dumps({'stamp': t, 'id': self.name, 'frame': 'world', 'truth': truth.tolist(),
                    'observation': None if observation is None else observation.tolist(), 'mean': None,
                    'covariance': None, 'forecast_dt': self.period, 'forecast': None, 'lost': lost, 'valid': valid, 'mode': mode, 'valid_until': valid_until}) + '\n')
            return
        mean, cov, forecast = result
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = now.to_msg(), 'world', self.name
        odom.pose.pose.position.x, odom.pose.pose.position.y = map(float, mean[:2])
        odom.pose.pose.orientation.w = 1.
        odom.twist.twist.linear.x, odom.twist.twist.linear.y = map(float, mean[2:])
        for i, j, a, b in ((0,0,0,0),(0,1,0,1),(1,0,1,0),(1,1,1,1)):
            odom.pose.covariance[i*6+j] = float(cov[a,b])
            odom.twist.covariance[i*6+j] = float(cov[a+2,b+2])
        if valid:
            self.estimate.publish(odom)
        path = RosPath(); path.header = odom.header
        for i, xy in enumerate(forecast['mean_positions']):
            pose = PoseStamped(); pose.header.frame_id = 'world'
            pose.header.stamp = (now + rclpy.duration.Duration(seconds=(i+1)*self.period)).to_msg()
            pose.pose.position.x, pose.pose.position.y = map(float, xy); pose.pose.orientation.w = 1.
            path.poses.append(pose)
        if valid:
            self.path.publish(path)
        if self.trace:
            self.trace.write(json.dumps({'stamp': t, 'id': self.name, 'frame': 'world', 'truth': truth.tolist(),
                'observation': None if observation is None else observation.tolist(), 'mean': mean.tolist(),
                'covariance': cov.tolist(), 'forecast_dt': self.period,
                'forecast': forecast['mean_positions'].tolist(), 'lost': lost, 'valid': valid, 'mode': mode, 'valid_until': valid_until}) + '\n')

    def destroy_node(self):
        if self.trace:
            self.trace.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PredictionNode(); rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
