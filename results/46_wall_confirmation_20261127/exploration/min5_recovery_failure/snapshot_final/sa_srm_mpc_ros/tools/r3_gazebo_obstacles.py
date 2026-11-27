"""Isolated Gazebo obstacle trajectories for bounded R3 experiments."""
import argparse
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from r3_scene_geometry import obstacle_position, validate_geometry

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
        return obstacle_position(self.scene, name, elapsed)

    def tick(self):
        if self.start is None: return
        t = max(0., self.get_clock().now().nanoseconds*1e-9-self.start)
        for name in (('r3_a', 'r3_b') if self.scene in ('dual', 'occlusion_cross') else ('r3_a',)):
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
    p = argparse.ArgumentParser(); p.add_argument('--scene', choices=('fault','crossing','head_on','head_on_long','dual','occlusion_cross'), required=True)
    p.add_argument('--seconds', type=float, default=80.)
    p.add_argument('--physical-collision', action='store_true',
                   help='spawn kinematic cylinders with collision geometry (radius 0.2 m)')
    p.add_argument('--static-cylinder', type=float, nargs=3, metavar=('X', 'Y', 'R'),
                   help='add one stationary collision cylinder at (X,Y) with radius R')
    args = p.parse_args()
    validate_geometry(args.scene, args.static_cylinder)
    physical = (Path(__file__).resolve().parents[1] / 'models/dynamic_cylinder.sdf').read_text() if args.physical_collision else None
    rclpy.init(); node = Driver(args.scene)
    try:
        if not node.spawn.wait_for_service(timeout_sec=20) or not node.move.wait_for_service(timeout_sec=20):
            raise RuntimeError('Gazebo services unavailable')
        for name in (('r3_a', 'r3_b') if args.scene in ('dual', 'occlusion_cross') else ('r3_a',)):
            x, y = node.position(name, 0.)
            req = SpawnEntity.Request(); req.name = name
            req.xml = physical.format(name=name, radius=0.2, height=1.0, rgba='0.12 0.42 0.95 1') if physical else SDF
            req.reference_frame = 'world'
            req.initial_pose.position.x = x; req.initial_pose.position.y = y
            req.initial_pose.position.z = .5; req.initial_pose.orientation.w = 1.
            future = node.spawn.call_async(req)
            while rclpy.ok() and not future.done(): rclpy.spin_once(node, timeout_sec=.1)
            if not future.result().success: raise RuntimeError(future.result().status_message)
        if args.static_cylinder is not None:
            x, y, radius = args.static_cylinder
            if radius <= 0:
                raise ValueError('static cylinder radius must be positive')
            req = SpawnEntity.Request()
            req.name, req.reference_frame = 'r3_static', 'world'
            req.xml = (f'<sdf version="1.6"><model name="r3_static"><static>true</static><link name="body">'
                       f'<collision name="collision"><geometry><cylinder><radius>{radius}</radius><length>1</length>'
                       f'</cylinder></geometry></collision><visual name="visual"><geometry><cylinder><radius>{radius}'
                       f'</radius><length>1</length></cylinder></geometry>'
                       f'<material><ambient>0.9 0.45 0.05 1</ambient><diffuse>0.9 0.45 0.05 1</diffuse>'
                       f'</material></visual></link></model></sdf>')
            req.initial_pose.position.x, req.initial_pose.position.y = x, y
            req.initial_pose.position.z, req.initial_pose.orientation.w = .5, 1.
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
