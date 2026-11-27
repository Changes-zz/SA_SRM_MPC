"""Lidar-only real deployment entry; no Gazebo and drive disabled by default."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg=lambda k:LaunchConfiguration(k).perform(context)
    boolean=lambda k:arg(k).lower()=='true'
    if boolean('drive_enabled') and boolean('shadow_mode'):
        raise ValueError('drive_enabled requires shadow_mode=false')
    share=Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    common={'use_sim_time':boolean('use_sim_time'), 'deployment':'real',
            'operator_confirmed':boolean('operator_confirmed'), 'estop_available':boolean('estop_available'),
            'estop_topic':arg('estop_topic'), 'lease_topic':arg('lease_topic'),
            'drive_event_topic':arg('drive_event_topic')}
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(Path(get_package_share_directory('sa_srm_mpc_ros'))/'launch/lidar_real.launch.py')),
            launch_arguments={'stage2_root':arg('stage1_root'),'config':arg('lidar_config'),
                **{k:arg(k) for k in ('fixed_frame','scan_topic','odom_topic','odom_velocity_frame',
                                     'use_sim_time','scan_noise_std','scan_delay','scan_seed')}}.items()),
        Node(package='sa_srm_mpc_ros',executable='safe_mpc_controller',parameters=[{
            **common,'stage1_root':arg('stage1_root'),'perception_mode':'lidar_scene',
            'fixed_frame':arg('fixed_frame'),'child_frame':arg('child_frame'),
            'odom_topic':arg('odom_topic'),'odom_velocity_frame':arg('odom_velocity_frame'),
            'shadow_mode':boolean('shadow_mode'),'command_speed_limit':float(arg('speed_limit')),
            'cmd_topic':'/sa_srm_mpc/diagnostic_cmd_vel','goal_x':float(arg('goal_x')),
            'goal_y':float(arg('goal_y')),'solve_budget':.15,'trace_path':arg('trace_path')}],output='screen'),
        Node(package='sa_srm_mpc_ros',executable='lease_to_cmd_vel',parameters=[{
            **common,'drive_enabled':boolean('drive_enabled'),'speed_limit':float(arg('speed_limit')),
            'cmd_topic':arg('cmd_topic') if boolean('drive_enabled') else '/sa_srm_mpc/dryrun/cmd_vel'}],output='screen'),
    ]


def generate_launch_description():
    share=Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    defaults={'lidar_config':str(share/'config/lidar_real.yaml'),'fixed_frame':'odom',
              'child_frame':'base_link','scan_topic':'/scan','odom_topic':'/odom',
              'odom_velocity_frame':'child','use_sim_time':'false','shadow_mode':'true',
              'drive_enabled':'false','speed_limit':'0.3','operator_confirmed':'false',
              'estop_available':'false','estop_topic':'/emergency_stop','cmd_topic':'/cmd_vel',
              'lease_topic':'/sa_srm_mpc/leased_cmd','drive_event_topic':'/sa_srm_mpc/lease_events',
              'goal_x':'1.0','goal_y':'0.0','trace_path':'',
              'scan_noise_std':'0.0','scan_delay':'0.0','scan_seed':'1'}
    return LaunchDescription([DeclareLaunchArgument('stage1_root'),
        *(DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()),OpaqueFunction(function=setup)])
