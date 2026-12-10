"""Static wall-only lidar smoke test; no scripted moving obstacles."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    share = Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    simulation_args = {name: arg(name) for name in (
        'stage1_root', 'world', 'spawn_x', 'spawn_y', 'spawn_yaw', 'goal_x',
        'goal_y', 'dry_run', 'shadow_mode', 'gui', 'speed_limit', 'solve_budget',
        'trace_path')}
    simulation_args['perception_mode'] = 'lidar_scene'
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/r1_isolated.launch.py')),
            launch_arguments=simulation_args.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/lidar_detection.launch.py')),
            launch_arguments={'stage2_root': arg('stage1_root'),
                              'config': arg('lidar_config')}.items()),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    defaults = {
        'world': str(share / 'worlds/demo_rectangular.world'),
        'lidar_config': str(share / 'config/lidar_walls.yaml'),
        'spawn_x': '-4.0', 'spawn_y': '-1.0', 'spawn_yaw': '0.0',
        'goal_x': '-1.0', 'goal_y': '-1.0', 'speed_limit': '0.2',
        'solve_budget': '0.15', 'trace_path': '', 'gui': 'false',
        'dry_run': 'true', 'shadow_mode': 'true',
    }
    return LaunchDescription([
        DeclareLaunchArgument('stage1_root'),
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        OpaqueFunction(function=setup),
    ])
