"""Independent Gazebo ground-truth position adapter and Stage 2 predictor."""
import json
import math
import sys
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import ClockType
from rclpy.time import Time
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class PredictionNode(Node):
    def __init__(self, parameter_overrides=None, node_name='obstacle_prediction'):
        super().__init__(node_name, parameter_overrides=parameter_overrides)
        defaults = {'stage2_root': '', 'model_name': 'dynamic_cylinder_00', 'observation_std': .15,
                    'acceleration_std': .05, 'sample_period': .1, 'horizon': 20,
                    'max_gap': 2., 'max_observation_age': .3, 'output_lifetime': .3, 'seed': 20261028, 'loss_start': -1., 'loss_end': -1., 'trace_path': '', 'observation_topic': ''}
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
        self.last_receipt_clock = None
        self.epoch = 0
        self.trace = open(p('trace_path'), 'w', buffering=1) if p('trace_path') else None
        self.estimate = self.create_publisher(Odometry, '~/estimate', 10)
        self.path = self.create_publisher(RosPath, '~/trajectory', 10)
        self.ellipses = self.create_publisher(MarkerArray, '~/uncertainty_95', 10)
        self.status = self.create_publisher(String, '~/status', 10)
        # Atomic full joint distribution: Odometry cannot represent the
        # position/velocity cross covariance needed by Stage 4 sampling.
        self.distribution = self.create_publisher(String, '~/distribution', 10)
        self.observation_topic = p('observation_topic')
        if self.observation_topic:
            self.create_subscription(PoseStamped, self.observation_topic, self.stamped_callback, 10)
        else:
            self.create_subscription(ModelStates, '/gazebo/model_states', self.callback, 10)

    def callback(self, msg):
        if self.name not in msg.name:
            return
        self.process_position(msg.pose[msg.name.index(self.name)].position, self.get_clock().now(), False)

    def stamped_callback(self, msg):
        if msg.header.frame_id != 'world':
            return
        self.process_position(msg.pose.position, Time.from_msg(msg.header.stamp, clock_type=ClockType.ROS_TIME), True)

    def process_position(self, pos, now, stamped):
        receipt = self.get_clock().now().nanoseconds * 1e-9
        t = now.nanoseconds * 1e-9
        if t <= 0:
            return
        if self.last_receipt_clock is not None and receipt < self.last_receipt_clock - 1e-6:
            self.tracker.reset()
            self.last_sample = None
            self.epoch += 1
        self.last_receipt_clock = receipt
        # Old/out-of-order messages cannot reset or move the filter backward.
        if self.last_sample is not None and t <= self.last_sample:
            return
        if stamped and (receipt-t >= self.max_observation_age or t-receipt >= self.max_observation_age):
            return
        if self.last_sample is not None and (
                math.floor(t / self.period + 1e-6) <= math.floor(self.last_sample / self.period + 1e-6)
                if stamped else t < self.last_sample + self.period - 1e-6):
            return
        truth = np.array([pos.x, pos.y])
        if not np.isfinite(truth).all():
            return
        self.last_sample = t
        lost = self.loss_start <= t < self.loss_end
        observation = None if lost else truth + self.rng.normal(0., self.std, 2)
        result = self.tracker.step(t, observation)
        valid, mode, valid_until = self.prediction_validity(t, self.tracker.last_observation, result is not None,
                                                          self.max_observation_age, self.output_lifetime)
        valid = valid and receipt < valid_until
        if not valid and mode != 'uninitialized':
            mode = 'stale'
        status = {'id': self.name, 'frame': 'world', 'stamp': t, 'epoch': self.epoch,
                  'last_observation_stamp': self.tracker.last_observation, 'source_stamp': t if stamped else None,
                  'receipt_stamp': receipt, 'source_to_receipt_sim': receipt-t if stamped else None,
                  'stamp_basis': 'gazebo_world_update' if stamped else 'ros_clock_at_model_states_receipt', 'valid': valid,
                  'mode': mode, 'valid_until': valid_until}
        self.status.publish(String(data=json.dumps(status)))
        if result is None:
            self.distribution.publish(String(data=json.dumps({**status, 'mean': None, 'covariance': None,
                'forecast_dt': self.period, 'mean_states': None, 'cov_states': None})))
            if self.trace:
                self.trace.write(json.dumps({**status, 'truth': truth.tolist(),
                    'observation': None if observation is None else observation.tolist(), 'mean': None,
                    'covariance': None, 'forecast_dt': self.period, 'forecast': None, 'lost': lost, 'valid': valid, 'mode': mode, 'valid_until': valid_until}) + '\n')
            return
        mean, cov, forecast = result
        self.distribution.publish(String(data=json.dumps({**status, 'mean': mean.tolist(),
            'covariance': cov.tolist(), 'forecast_dt': self.period,
            'acceleration_std': self.tracker.acceleration_std,
            'mean_states': forecast['mean_states'].tolist(), 'cov_states': forecast['cov_states'].tolist()}, allow_nan=False)))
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
            markers = MarkerArray()
            # The 95% contour of the predicted bivariate Gaussian is an
            # ellipse with principal semi-axes sqrt(chi2_2(.95)*eigenvalue).
            for i, (xy, covariance) in enumerate(zip(forecast['mean_positions'], forecast['cov_states'])):
                eigenvalues, eigenvectors = np.linalg.eigh(covariance[:2, :2])
                eigenvalues = np.maximum(eigenvalues, 0.)
                angle = math.atan2(eigenvectors[1, 1], eigenvectors[0, 1])
                marker = Marker()
                marker.header = odom.header
                marker.ns, marker.id = self.name, i
                marker.type, marker.action = Marker.CYLINDER, Marker.ADD
                marker.pose.position.x, marker.pose.position.y = map(float, xy)
                marker.pose.position.z = .02
                marker.pose.orientation.z = math.sin(angle / 2.)
                marker.pose.orientation.w = math.cos(angle / 2.)
                marker.scale.x = float(2. * math.sqrt(5.991464547 * eigenvalues[1]))
                marker.scale.y = float(2. * math.sqrt(5.991464547 * eigenvalues[0]))
                marker.scale.z = .02
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .5, 0., .15
                marker.lifetime = rclpy.duration.Duration(seconds=.4).to_msg()
                markers.markers.append(marker)
            self.ellipses.publish(markers)
        if self.trace:
            self.trace.write(json.dumps({**status, 'truth': truth.tolist(),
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
