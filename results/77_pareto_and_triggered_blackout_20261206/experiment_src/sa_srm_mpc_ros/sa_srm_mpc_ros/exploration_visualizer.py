"""Thin style/TF adapter reusing dynamic_obstacles_sim's map and trail logic."""
from copy import deepcopy

from dynamic_obstacles_sim.exploration_visualizer import ExplorationVisualizer
from geometry_msgs.msg import Point
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

# Bottom-to-top reference bands, matching scene1's visual palette. Geometry
# still comes exclusively from the upstream static-map marker, never Gazebo.
WALL_COLORS = ((.06, .36, .10), (.14, .64, .20), (.96, .77, .08),
               (.98, .38, .04), (.88, .08, .04))
FLOOR_COLOR = (147/255, 175/255, 189/255, 1.0)


class MapPalettePublisher:
    """Decorate the upstream publisher; keep its grid-to-marker implementation."""
    def __init__(self, publisher):
        self.publisher = publisher

    def publish(self, message):
        styled = []
        for marker in message.markers:
            if marker.ns == 'explored_free_cells':
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = FLOOR_COLOR
                # Fill each cell completely; RViz draws a thin white grid above
                # it, instead of leaving the previous wide dark tile gaps.
                marker.scale.x /= .94
                marker.scale.y /= .94
            elif marker.ns == 'explored_obstacles':
                height = marker.scale.z / len(WALL_COLORS)
                for index, color in enumerate(WALL_COLORS):
                    band = deepcopy(marker)
                    band.id = marker.id + index
                    band.scale.z = height
                    band.color.r, band.color.g, band.color.b = color
                    band.color.a = 1.0
                    band.points = [Point(x=p.x, y=p.y, z=(index+.5)*height) for p in marker.points]
                    styled.append(band)
                continue
            styled.append(marker)
        message.markers = styled
        self.publisher.publish(message)


class StyledExplorationVisualizer(ExplorationVisualizer):
    def __init__(self):
        super().__init__()
        # The current upstream version has no graph. Honor the requested flag
        # explicitly without altering the external package's source/install.
        if not self.has_parameter('show_navigation_graph'):
            self.declare_parameter('show_navigation_graph', False)
        self.declare_parameter('fixed_frame', 'world')
        self.frame_id = self.get_parameter('fixed_frame').value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.map_3d_publisher = MapPalettePublisher(self.map_3d_publisher)
        self.last_odom_stamp = None

    def _odom_callback(self, message):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if self.last_odom_stamp is not None and stamp < self.last_odom_stamp:
            self.trail.clear()
        self.last_odom_stamp = stamp
        if not message.header.frame_id:
            return
        if message.header.frame_id != self.frame_id:
            try:
                tf = self.buffer.lookup_transform(self.frame_id, message.header.frame_id,
                                                  Time.from_msg(message.header.stamp))
            except TransformException:
                return
            # Only the position is consumed by the original trail callback.
            message = deepcopy(message)
            p, q, t = message.pose.pose.position, tf.transform.rotation, tf.transform.translation
            x, y, z = p.x, p.y, p.z
            tx, ty, tz = 2*(q.y*z-q.z*y), 2*(q.z*x-q.x*z), 2*(q.x*y-q.y*x)
            p.x = x+q.w*tx+q.y*tz-q.z*ty+t.x
            p.y = y+q.w*ty+q.z*tx-q.x*tz+t.y
            p.z = z+q.w*tz+q.x*ty-q.y*tx+t.z
            message.header.frame_id = self.frame_id
        super()._odom_callback(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StyledExplorationVisualizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
