"""Isolated acceptance environment: wheel targets are unconditionally zero."""
import os
from pathlib import Path
import shutil
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('dynamic_obstacles_sim'))
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    ours = Path(get_package_share_directory('sa_srm_mpc_ros'))
    plugin_path = str(Path(get_package_prefix('sa_srm_mpc_gazebo')) / 'lib')
    plugin_path += os.pathsep + os.environ.get('GAZEBO_PLUGIN_PATH', '')
    os.environ['GAZEBO_PLUGIN_PATH'] = plugin_path
    resource_path = os.pathsep.join(filter(None, [os.environ.get('GAZEBO_RESOURCE_PATH', ''), '/usr/share/gazebo-11']))
    os.environ['GAZEBO_RESOURCE_PATH'] = resource_path
    temporary = tempfile.TemporaryDirectory(prefix='sa_lease_dry_')
    shutil.copytree(share / 'meshes', Path(temporary.name) / 'meshes')
    robot = (share / 'urdf/fael_jackal.urdf').read_text().replace(
        'package://dynamic_obstacles_sim/', f'file://{temporary.name}/')
    old = 'filename="libgazebo_ros_diff_drive.so">'
    if robot.count(old) != 1:
        raise RuntimeError('Expected exactly one Jackal drive plugin')
    robot = robot.replace(old, 'filename="libsa_lease_diff_drive.so"><lease_dry_run>true</lease_dry_run>')
    return LaunchDescription([
        DeclareLaunchArgument('stage1_root', default_value=''),
        DeclareLaunchArgument('world', default_value=str(share / 'gazebo/dynamic_obstacles_empty.world')),
        DeclareLaunchArgument('enable_shadow_controller', default_value='false'),
        DeclareLaunchArgument('trace_path', default_value=''),
        DeclareLaunchArgument('odom_topic', default_value='/ground_truth/odom'),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda context: temporary.cleanup() or [])])),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugin_path),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', '/usr/share/gazebo-11/models'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo / 'launch/gazebo.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'gui': 'false', 'server_required': 'true',
                              'params_file': str(ours / 'config/gazebo_clock.yaml')}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot, 'use_sim_time': True}], output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-topic', 'robot_description', '-entity', 'fael_jackal', '-z', '0.0655'], output='screen'),
        TimerAction(period=4.0, actions=[Node(package='sa_srm_mpc_ros', executable='safe_mpc_controller',
             condition=IfCondition(LaunchConfiguration('enable_shadow_controller')), output='screen',
             parameters=[{'stage1_root': LaunchConfiguration('stage1_root'), 'shadow_mode': True,
                          'trace_path': LaunchConfiguration('trace_path'),
                          'odom_topic': LaunchConfiguration('odom_topic'), 'use_sim_time': True}])]),
    ])
