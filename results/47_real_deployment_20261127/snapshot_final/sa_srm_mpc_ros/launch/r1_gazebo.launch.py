"""Isolated empty-world Gazebo setup; control must be explicitly enabled."""
from pathlib import Path
import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction, RegisterEventHandler, OpaqueFunction
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('dynamic_obstacles_sim'))
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    ours = Path(get_package_share_directory('sa_srm_mpc_ros'))
    # gazebo_ros computes nested process paths from os.environ, not launch context.
    # Retain the Classic media/shaders alongside paths exported by ROS packages.
    paths = [p for p in os.environ.get('GAZEBO_RESOURCE_PATH', '').split(os.pathsep) if p]
    prefixes = [Path(os.environ.get('GAZEBO_INSTALL_PREFIX', '/usr')), Path('/usr/local')]
    executable = shutil.which('gzclient')
    if executable:
        prefixes.append(Path(executable).resolve().parent.parent)
    for prefix in prefixes:
        resource = prefix / 'share/gazebo-11'
        if (resource / 'media/materials/scripts/gazebo.material').is_file():
            paths.append(str(resource))
    resource_path = os.pathsep.join(dict.fromkeys(paths))
    os.environ['GAZEBO_RESOURCE_PATH'] = resource_path
    # Gazebo Classic can corrupt non-ASCII mesh paths in protobuf. Copy the
    # unmodified existing meshes to a temporary ASCII-only path for this launch.
    temporary = tempfile.TemporaryDirectory(prefix='sa_srm_mpc_r1_')
    shutil.copytree(share / 'meshes', Path(temporary.name) / 'meshes')
    robot = (share / 'urdf/fael_jackal.urdf').read_text().replace(
        'package://dynamic_obstacles_sim/', f'file://{temporary.name}/')
    arg = LaunchConfiguration
    return LaunchDescription([
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda context: temporary.cleanup() or [])])),
        DeclareLaunchArgument('stage1_root', description='Absolute original SA-SRM-MPC root'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('enable_control', default_value='false'),
        DeclareLaunchArgument('goal_x', default_value='0.2'),
        DeclareLaunchArgument('goal_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('trace_path', default_value=''),
        DeclareLaunchArgument('shadow_mode', default_value='true'),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', resource_path),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', '/usr/share/gazebo-11/models'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo / 'launch/gazebo.launch.py')),
            launch_arguments={'world': str(share / 'gazebo/dynamic_obstacles_empty.world'),
                              'gui': arg('gui'), 'server_required': 'true',
                              'params_file': str(ours / 'config/gazebo_clock.yaml')}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot, 'use_sim_time': True}], output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-topic', 'robot_description', '-entity', 'fael_jackal', '-z', '0.0655',
                        '-Y', arg('spawn_yaw')], output='screen'),
        Node(package='sa_srm_mpc_ros', executable='odom_tf', parameters=[{'use_sim_time': True}], output='screen'),
        TimerAction(period=5.0, actions=[Node(package='sa_srm_mpc_ros', executable='safe_mpc_controller',
             condition=IfCondition(arg('enable_control')), output='screen',
             parameters=[{'stage1_root': arg('stage1_root'), 'goal_x': arg('goal_x'),
                          'goal_y': arg('goal_y'), 'trace_path': arg('trace_path'),
                          'odom_velocity_frame': 'world',
                          'shadow_mode': arg('shadow_mode'), 'use_sim_time': True}])]),
    ])
