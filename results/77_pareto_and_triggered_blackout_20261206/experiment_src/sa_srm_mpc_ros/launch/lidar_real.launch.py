"""Experimental scan-time extractor, bridge and upstream tracker; no drive."""
from pathlib import Path
import yaml
import sys
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    cfg = yaml.safe_load(Path(arg('config')).read_text())
    use_sim = arg('use_sim_time').lower() == 'true'
    if arg('scan_topic'): cfg['scan_topic']=arg('scan_topic')
    for key in ('fixed_frame','odom_topic','odom_velocity_frame'):
        if arg(key): cfg['bridge'][key]=arg(key)
    cfg['tracker']['frame_id']=cfg['bridge'].get('fixed_frame','world')
    noise, delay = float(arg('scan_noise_std')), float(arg('scan_delay'))
    if not all(math.isfinite(x) and x >= 0 for x in (noise, delay)):
        raise ValueError('invalid scan impairment')
    relay = []
    if noise or delay:
        original = cfg['scan_topic']
        cfg['scan_topic'] = '/sa_srm_mpc/validation/scan'
        relay = [ExecuteProcess(cmd=[sys.executable, str(Path(arg('stage2_root'))/'sa_srm_mpc_ros/tools/scan_impairment.py'),
            '--input', original, '--output', cfg['scan_topic'], '--noise-std', str(noise), '--delay', str(delay),
            '--seed', arg('scan_seed'), '--ros-args', '-p', 'use_sim_time:='+str(use_sim).lower()], output='screen')]
    extractor = {'active': True, 'use_sim_time': use_sim, **cfg['extractor']}
    bridge = {'use_sim_time': use_sim, 'stage2_root': arg('stage2_root'), 'scan_topic': cfg['scan_topic'], **cfg['bridge']}
    tracker = {'active': True, 'use_sim_time': use_sim, **cfg['tracker']}
    return relay + [
        Node(package='obstacle_detector', executable='obstacle_extractor_node', name='obstacle_extractor',
             remappings=[('scan', cfg['scan_topic'])], parameters=[extractor], output='screen'),
        Node(package='sa_srm_mpc_ros', executable='lidar_obstacle_bridge', name='lidar_obstacle_bridge',
             parameters=[bridge], output='screen'),
        Node(package='obstacle_detector', executable='obstacle_tracker_node', name='obstacle_tracker',
             remappings=[('raw_obstacles', '/sa_srm_mpc/perception/world_raw_obstacles')],
             parameters=[tracker], output='screen'),
    ]


def generate_launch_description():
    default = str(Path(get_package_share_directory('sa_srm_mpc_gazebo'))/'config/lidar_real.yaml')
    return LaunchDescription([DeclareLaunchArgument('config', default_value=default),
                              DeclareLaunchArgument('stage2_root'),
                              *(DeclareLaunchArgument(k,default_value='') for k in ('fixed_frame','scan_topic','odom_topic','odom_velocity_frame')),
                              DeclareLaunchArgument('scan_noise_std', default_value='0.0'),
                              DeclareLaunchArgument('scan_delay', default_value='0.0'),
                              DeclareLaunchArgument('scan_seed', default_value='1'),
                              DeclareLaunchArgument('use_sim_time', default_value='true'),
                              OpaqueFunction(function=setup)])
