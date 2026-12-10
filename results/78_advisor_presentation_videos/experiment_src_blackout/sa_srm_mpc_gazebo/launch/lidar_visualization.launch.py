"""Attach read-only RViz displays to an existing lidar run; starts no simulator/control."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    use_sim = arg('use_sim_time').lower() == 'true'
    share = Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    visual_map = '/sa_srm_mpc/visualization/static_map'
    common = {'use_sim_time': use_sim, 'fixed_frame': arg('fixed_frame')}
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', str(share/'config/lidar_scene_view.rviz'), '-f', arg('fixed_frame')],
                parameters=[{'use_sim_time': use_sim}],
                condition=IfCondition(LaunchConfiguration('rviz')), output='screen')
    return [
        Node(package='dynamic_obstacles_sim', executable='static_map', name='visual_static_map',
             parameters=[{'use_sim_time': use_sim, 'map_file': arg('map_file'),
                          'resolution': 1.0, 'frame_id': arg('fixed_frame')}],
             remappings=[('/map', visual_map), ('/static_map/markers', '/sa_srm_mpc/visualization/static_cells')],
             condition=IfCondition(LaunchConfiguration('show_static_map')), output='screen'),
        Node(package='sa_srm_mpc_ros', executable='exploration_visualizer', name='exploration_visualizer',
             parameters=[{**common, 'obstacle_height': float(arg('obstacle_height')),
                          'show_navigation_graph': False}],
             remappings=[('/map', visual_map), ('/ground_truth/odom', arg('odom_topic'))], output='screen'),
        Node(package='sa_srm_mpc_ros', executable='lidar_perception_visualizer',
             parameters=[{**common, 'sensor_frame': arg('sensor_frame'), 'goal_frame': arg('goal_frame'),
                          'goal_x': float(arg('goal_x')), 'goal_y': float(arg('goal_y')),
                          'prediction_steps': int(arg('prediction_steps')),
                          'dynamic_roi_radius': float(arg('dynamic_roi_radius'))}], output='screen'),
        RegisterEventHandler(OnProcessExit(target_action=rviz,
                             on_exit=[EmitEvent(event=Shutdown(reason='RViz closed'))])),
        rviz,
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    defaults = {'map_file': str(share/'maps/scene1.txt'), 'fixed_frame': 'world',
                'goal_frame': 'world', 'sensor_frame': 'VLP_16', 'odom_topic': '/odom',
                'goal_x': '0.0', 'goal_y': '4.0', 'dynamic_roi_radius': '6.0',
                'prediction_steps': '20',
                'obstacle_height': '5.0',
                'show_static_map': 'true', 'use_sim_time': 'true', 'rviz': 'true'}
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
                              OpaqueFunction(function=setup)])
