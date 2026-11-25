"""Experimental scan-time extractor, bridge and upstream tracker; no drive."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    cfg = yaml.safe_load(Path(arg('config')).read_text())
    use_sim = arg('use_sim_time').lower() == 'true'
    extractor = {'active': True, 'use_sim_time': use_sim, **cfg['extractor']}
    bridge = {'use_sim_time': use_sim, 'stage2_root': arg('stage2_root'), 'scan_topic': cfg['scan_topic'], **cfg['bridge']}
    tracker = {'active': True, 'use_sim_time': use_sim, **cfg['tracker']}
    return [
        Node(package='obstacle_detector', executable='obstacle_extractor_node', name='obstacle_extractor',
             remappings=[('scan', cfg['scan_topic'])], parameters=[extractor], output='screen'),
        Node(package='sa_srm_mpc_ros', executable='lidar_obstacle_bridge', name='lidar_obstacle_bridge',
             parameters=[bridge], output='screen'),
        Node(package='obstacle_detector', executable='obstacle_tracker_node', name='obstacle_tracker',
             remappings=[('raw_obstacles', '/sa_srm_mpc/perception/world_raw_obstacles')],
             parameters=[tracker], output='screen'),
    ]


def generate_launch_description():
    default = str(Path(get_package_share_directory('sa_srm_mpc_gazebo'))/'config/lidar_sim.yaml')
    return LaunchDescription([DeclareLaunchArgument('config', default_value=default),
                              DeclareLaunchArgument('stage2_root'),
                              DeclareLaunchArgument('use_sim_time', default_value='true'),
                              OpaqueFunction(function=setup)])
