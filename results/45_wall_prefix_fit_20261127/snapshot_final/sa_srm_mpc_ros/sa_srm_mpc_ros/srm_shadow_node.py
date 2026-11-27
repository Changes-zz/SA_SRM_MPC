"""Read-only ROS shadow worker for the existing Stage 4 SRM solver."""
import hashlib
import json
import math
import multiprocessing as mp
import sys
import time
from pathlib import Path
import yaml

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry


def result_usable(accepted, fresh_state, valid_prediction):
    return bool(accepted and fresh_state and valid_prediction)


def worker_main(conn, root):
    sys.path.insert(0, root)
    from .srm_shadow import ShadowEngine
    engine = ShadowEngine(Path(root) / 'integration_config.yaml')
    try:
        while True:
            request = conn.recv()
            worker_started = time.monotonic()
            try:
                response = engine.solve(request)
            except Exception as exc:
                response = {'request': request, 'accepted': False,
                            'fallback_reason': 'worker_exception', 'message': repr(exc)}
            response['worker_started_steady'] = worker_started
            response['worker_finished_steady'] = time.monotonic()
            conn.send(response)
    except (EOFError, BrokenPipeError, OSError):
        pass
    finally:
        conn.close()


class ShadowNode(Node):
    def __init__(self):
        super().__init__('srm_shadow')
        self.declare_parameter('project_root', '')
        self.declare_parameter('obstacle_topics', ['/obstacle_prediction/distribution'])
        self.declare_parameter('trace_path', '')
        self.declare_parameter('max_receipt_age', .3)
        root = Path(self.get_parameter('project_root').value).resolve()
        if not (root/'integration_config.yaml').is_file() or not (root/'config.yaml').is_file():
            raise ValueError('project_root must contain the Stage 4 and base configuration')
        topics = self.get_parameter('obstacle_topics').value
        if not topics or len(set(topics)) != len(topics) or any(not isinstance(x, str) or not x for x in topics):
            raise ValueError('obstacle_topics must contain unique topic names')
        self.max_receipt_age = float(self.get_parameter('max_receipt_age').value)
        if not math.isfinite(self.max_receipt_age) or self.max_receipt_age <= 0:
            raise ValueError('invalid max_receipt_age')
        trace = self.get_parameter('trace_path').value
        if not trace:
            raise ValueError('a new trace_path is required for shadow evaluation')
        self.trace = open(trace, 'x', buffering=1)
        self.digest = {name: hashlib.sha256((root/name).read_bytes()).hexdigest()
                       for name in ('integration_config.yaml', 'config.yaml')}
        self.root = root
        self.sampling_seed = int(yaml.safe_load((root/'integration_config.yaml').read_text())['simulation']['sampling_seed'])
        self.distributions = {}
        self.epoch = None
        self.sequence = 0
        self.pending = None
        self.latest_odom = None
        ctx = mp.get_context('spawn')
        self.conn, child = ctx.Pipe()
        self.process = ctx.Process(target=worker_main, args=(child, str(root)), daemon=True)
        self.process.start()
        child.close()
        self.subscriptions_obstacles = [self.create_subscription(String, topic,
            lambda msg, topic=topic: self.on_distribution(topic, msg), 10) for topic in topics]
        self.topics = tuple(topics)
        self.create_subscription(String, '/sa_srm_mpc/shadow_input', self.on_input, 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 10)
        # A completed worker result must not wait up to 20 ms merely for the
        # next poll; the 100 ms freshness limit is unchanged.
        self.timer = self.create_timer(.005, self.on_poll, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.record('started', config_sha256=self.digest, topics=topics)

    def record(self, event, **fields):
        self.trace.write(json.dumps({'event': event, 'steady': time.monotonic(), **fields}, allow_nan=False) + '\n')

    def on_distribution(self, topic, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict) or not isinstance(value.get('id'), str):
                raise ValueError('invalid distribution')
            self.distributions[topic] = (value, time.monotonic())
        except (ValueError, TypeError):
            self.distributions.pop(topic, None)

    def on_odom(self, msg):
        self.latest_odom = {'stamp': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                            'received_steady': time.monotonic()}

    def on_input(self, msg):
        if self.pending is not None:
            return
        try:
            data = json.loads(msg.data)
            now = self.get_clock().now().nanoseconds * 1e-9
            steady = time.monotonic()
            if self.epoch is not None and data['epoch'] != self.epoch:
                self.distributions.clear()
            self.epoch = data['epoch']
            if not 0 <= now - data['stamp'] < .1:
                raise ValueError('robot state stale or ahead of clock')
            obstacles = []
            for topic in self.topics:
                distribution, received = self.distributions[topic]
                if not distribution['valid']:
                    raise ValueError('obstacle prediction marked invalid')
                if not 0 <= steady-received < self.max_receipt_age:
                    raise ValueError('obstacle receipt stale')
                if now >= distribution['valid_until'] or data['stamp'] >= distribution['valid_until']:
                    raise ValueError('obstacle validity expired')
                if distribution['stamp'] > data['stamp']:
                    raise ValueError('obstacle posterior newer than robot state')
                obstacles.append(distribution)
            if len({item['id'] for item in obstacles}) != len(obstacles):
                raise ValueError('duplicate obstacle ID')
            if not self.process.is_alive():
                raise ValueError('shadow worker exited')
            if any(hashlib.sha256((self.root/name).read_bytes()).hexdigest() != digest
                   for name, digest in self.digest.items()):
                raise ValueError('configuration changed; restart shadow worker')
            self.sequence += 1
            request = {**data, 'obstacles': obstacles, 'seed': self.sampling_seed + self.sequence}
            self.conn.send(request)
            self.pending = (steady, min(x['valid_until'] for x in obstacles), data['stamp'], now)
        except (KeyError, TypeError, ValueError, OverflowError, BrokenPipeError, OSError) as exc:
            self.record('fallback', reason='input_unavailable', detail=str(exc))

    def on_poll(self):
        if self.pending is None:
            return
        if not self.process.is_alive() and not self.conn.poll():
            self.record('fallback', reason='worker_exited')
            self.pending = None
            return
        if not self.conn.poll():
            return
        try:
            response = self.conn.recv()
            now = self.get_clock().now().nanoseconds * 1e-9
            fresh_state = 0 <= now-self.pending[2] < .1
            valid_prediction = now < self.pending[1]
            self.record('result', completed_ros=now, end_to_end=time.monotonic()-self.pending[0],
                        input_received_steady=self.pending[0], input_received_ros=self.pending[3],
                        latest_odom=self.latest_odom,
                        inputs_still_valid=valid_prediction, state_still_fresh=fresh_state,
                        usable=result_usable(response.get('accepted'), fresh_state, valid_prediction), **response)
        except (EOFError, BrokenPipeError, OSError, ValueError) as exc:
            self.record('fallback', reason='worker_receive', detail=str(exc))
        self.pending = None

    def destroy_node(self):
        if self.process.is_alive():
            self.process.terminate()
        self.process.join(timeout=.5)
        self.conn.close()
        self.trace.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ShadowNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
