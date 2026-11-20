"""Isolated Gazebo obstacle trajectories for bounded R3 experiments."""
import argparse
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from gazebo_msgs.srv import SpawnEntity, SetEntityState

SDF = '''<sdf version="1.6"><model name="obstacle"><static>true</static><link name="body"><visual name="v"><geometry><cylinder><radius>0.2</radius><length>1</length></cylinder></geometry></visual></link></model></sdf>'''


class Driver(Node):
    def __init__(self, scene):
        super().__init__('r3_obstacle_driver', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.scene = scene
        self.spawn = self.create_client(SpawnEntity, '/spawn_entity')
        self.move = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        self.start = None
        self.pending = {}
        self.failed = None
        self.create_timer(.05, self.tick)

    def position(self, name, elapsed):
        if self.scene == 'fault': return (1.2, -.9)
        if self.scene == 'crossing': return (1.1, -1.5 + .12*elapsed)
        if self.scene == 'head_on': return (2.2 - .08*elapsed, 0.)
        if self.scene == 'head_on_long': return (4.0 - .08*elapsed, 0.)
        return ((1.1, -1.5+.12*elapsed) if name == 'r3_a' else (2.4-.08*elapsed, .6))

    def tick(self):
        if self.start is None: return
        t = max(0., self.get_clock().now().nanoseconds*1e-9-self.start)
        for name in (('r3_a', 'r3_b') if self.scene == 'dual' else ('r3_a',)):
            old = self.pending.get(name)
            if old is not None:
                if not old.done(): continue
                if old.exception() or not old.result().success:
                    self.failed = 'Gazebo rejected obstacle update'; return
            x, y = self.position(name, t)
            req = SetEntityState.Request(); req.state.name = name; req.state.reference_frame = 'world'
            req.state.pose.position.x = x; req.state.pose.position.y = y
            req.state.pose.position.z = .5; req.state.pose.orientation.w = 1.
            self.pending[name] = self.move.call_async(req)


def main():
    p = argparse.ArgumentParser(); p.add_argument('--scene', choices=('fault','crossing','head_on','head_on_long','dual'), required=True)
    p.add_argument('--seconds', type=float, default=80.); args = p.parse_args()
    rclpy.init(); node = Driver(args.scene)
    try:
        if not node.spawn.wait_for_service(timeout_sec=20) or not node.move.wait_for_service(timeout_sec=20):
            raise RuntimeError('Gazebo services unavailable')
        for name in (('r3_a', 'r3_b') if args.scene == 'dual' else ('r3_a',)):
            x, y = node.position(name, 0.)
            req = SpawnEntity.Request(); req.name = name; req.xml = SDF; req.reference_frame = 'world'
            req.initial_pose.position.x = x; req.initial_pose.position.y = y
            req.initial_pose.position.z = .5; req.initial_pose.orientation.w = 1.
            future = node.spawn.call_async(req)
            while rclpy.ok() and not future.done(): rclpy.spin_once(node, timeout_sec=.1)
            if not future.result().success: raise RuntimeError(future.result().status_message)
        while rclpy.ok() and node.get_clock().now().nanoseconds == 0: rclpy.spin_once(node, timeout_sec=.1)
        node.start = node.get_clock().now().nanoseconds*1e-9
        deadline = time.monotonic()+args.seconds
        while rclpy.ok() and time.monotonic() < deadline and not node.failed:
            rclpy.spin_once(node, timeout_sec=.1)
        if node.failed: raise RuntimeError(node.failed)
    finally:
        node.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__': main()
