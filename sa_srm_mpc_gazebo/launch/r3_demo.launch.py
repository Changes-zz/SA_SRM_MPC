"""Interactive R3 demo; invoke in an isolated local ROS/Gazebo domain."""
from pathlib import Path
import sys
import math
import importlib.util
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    root = Path(arg('stage1_root')).resolve()
    share = Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    obstacle_cmd = [sys.executable, str(root / 'sa_srm_mpc_ros/tools/r3_gazebo_obstacles.py'),
                    '--scene', arg('scene'), '--seconds', '3600', '--physical-collision']
    models = ('r3_a', 'r3_b') if arg('scene') == 'dual' else ('r3_a',)
    topics = ','.join('/r3_predictor_' + name + '/distribution' for name in models)
    static = arg('static_cylinder').strip()
    geometry_spec = importlib.util.spec_from_file_location('r3_scene_geometry', root / 'sa_srm_mpc_ros/tools/r3_scene_geometry.py')
    geometry = importlib.util.module_from_spec(geometry_spec)
    geometry_spec.loader.exec_module(geometry)
    configured_static = yaml.safe_load((root / 'integration_config.yaml').read_text()).get('static_obstacles', [])
    if static:
        parts = static.split(',')
        if len(parts) != 3:
            raise ValueError('static_cylinder must contain x,y,radius')
        values = [float(x) for x in parts]
        if (not all(math.isfinite(x) for x in values) or values[2] <= 0 or
                len(configured_static) != 1 or len(configured_static[0]) != 3 or
                any(abs(a-float(b)) > 1e-9 for a, b in zip(values, configured_static[0]))):
            raise ValueError('static_cylinder must match the one configured static obstacle')
        geometry.validate_geometry(arg('scene'), values)
        obstacle_cmd.extend(['--static-cylinder', *parts])
    elif configured_static:
        raise ValueError('demo static obstacle must match a spawned static cylinder')
    else:
        geometry.validate_geometry(arg('scene'))
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/r1_isolated.launch.py')),
            launch_arguments={'stage1_root': str(root), 'dry_run': 'false', 'shadow_mode': 'false',
                              'gui': arg('gui'), 'goal_x': arg('goal_x'), 'goal_y': arg('goal_y'),
                              'world': arg('world'), 'spawn_x': arg('spawn_x'),
                              'spawn_y': arg('spawn_y'), 'spawn_yaw': arg('spawn_yaw'),
                              'trace_path': arg('trace_path'),
                              'solve_budget': arg('solve_budget'),
                              'speed_limit': arg('speed_limit'), 'observation_models': ','.join(models),
                              'avoidance_topics': topics}.items()),
        TimerAction(period=2., actions=[ExecuteProcess(cmd=obstacle_cmd, output='screen')]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'config/r3_demo.rviz')],
             parameters=[{'use_sim_time': True}], output='screen', condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('stage1_root'),
                              DeclareLaunchArgument('world', default_value=''),
                              DeclareLaunchArgument('spawn_x', default_value='0.0'),
                              DeclareLaunchArgument('spawn_y', default_value='0.0'),
                              DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
                              DeclareLaunchArgument('goal_x', default_value='4.0'),
                              DeclareLaunchArgument('goal_y', default_value='0.0'),
                              DeclareLaunchArgument('trace_path', default_value=''),
                              DeclareLaunchArgument('scene', default_value='head_on_long'),
                              DeclareLaunchArgument('speed_limit', default_value='0.4'),
                              DeclareLaunchArgument('solve_budget', default_value='0.15'),
                              DeclareLaunchArgument('static_cylinder', default_value=''),
                              DeclareLaunchArgument('gui', default_value='true'),
                              DeclareLaunchArgument('rviz', default_value='true'),
                              OpaqueFunction(function=setup)])
