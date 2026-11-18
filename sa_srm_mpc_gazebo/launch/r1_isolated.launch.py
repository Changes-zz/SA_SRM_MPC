"""Isolated R1 experiment with the existing lease-aware simulated drive."""
import os
from pathlib import Path
import shutil
import tempfile
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    dry = arg('dry_run').lower()
    shadow = arg('shadow_mode').lower()
    if dry not in ('true', 'false') or shadow not in ('true', 'false'):
        raise ValueError('dry_run and shadow_mode must be true or false')
    if shadow == 'true' and dry == 'false':
        raise ValueError('shadow runs must keep the wheel dry-run enabled')
    share = Path(get_package_share_directory('dynamic_obstacles_sim'))
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    ours = Path(get_package_share_directory('sa_srm_mpc_ros'))
    plugin = str(Path(get_package_prefix('sa_srm_mpc_gazebo')) / 'lib') + os.pathsep + os.environ.get('GAZEBO_PLUGIN_PATH', '')
    resource = os.pathsep.join(filter(None, [os.environ.get('GAZEBO_RESOURCE_PATH', ''), '/usr/share/gazebo-11']))
    os.environ['GAZEBO_PLUGIN_PATH'], os.environ['GAZEBO_RESOURCE_PATH'] = plugin, resource
    temp = tempfile.TemporaryDirectory(prefix='sa_r1_isolated_')
    shutil.copytree(share / 'meshes', Path(temp.name) / 'meshes')
    robot = (share / 'urdf/fael_jackal.urdf').read_text().replace(
        'package://dynamic_obstacles_sim/', f'file://{temp.name}/')
    old = 'filename="libgazebo_ros_diff_drive.so">'
    if robot.count(old) != 1:
        raise RuntimeError('expected one Jackal drive')
    robot = robot.replace(old, f'filename="libsa_lease_diff_drive.so"><lease_dry_run>{dry}</lease_dry_run>')
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda c: temp.cleanup() or [])])),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugin),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', resource),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', '/usr/share/gazebo-11/models'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo / 'launch/gazebo.launch.py')),
            launch_arguments={'world': str(share / 'gazebo/dynamic_obstacles_empty.world'), 'gui': 'false',
                              'server_required': 'true', 'params_file': str(ours / 'config/gazebo_clock.yaml')}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot, 'use_sim_time': True}], output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-topic', 'robot_description', '-entity', 'fael_jackal', '-z', '0.0655', '-Y', arg('spawn_yaw')], output='screen'),
        Node(package='sa_srm_mpc_ros', executable='odom_tf', parameters=[{'use_sim_time': True}], output='screen'),
        TimerAction(period=4., actions=[Node(package='sa_srm_mpc_ros', executable='safe_mpc_controller',
             parameters=[{'stage1_root': arg('stage1_root'), 'shadow_mode': shadow == 'true',
                          'command_speed_limit': float(arg('speed_limit')), 'goal_x': float(arg('goal_x')),
                          'position_tolerance': float(arg('position_tolerance')),
                          'goal_y': float(arg('goal_y')), 'odom_topic': arg('odom_topic'),
                          # Gazebo P3D publishes world-frame velocities despite the odom child frame.
                          'odom_velocity_frame': 'world',
                          'trace_path': arg('trace_path'), 'use_sim_time': True}], output='screen')]),
    ]


def generate_launch_description():
    defaults = {'stage1_root': '', 'dry_run': 'true', 'shadow_mode': 'true',
                'speed_limit': '0.12', 'goal_x': '0.2', 'goal_y': '0.0',
                'spawn_yaw': '0.0', 'trace_path': '', 'odom_topic': '/ground_truth/odom',
                'position_tolerance': '-1.0'}
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
                              OpaqueFunction(function=setup)])
