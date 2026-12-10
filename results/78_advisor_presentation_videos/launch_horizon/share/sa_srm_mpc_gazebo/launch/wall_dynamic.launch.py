"""scene1 lidar wall/cylinder experiments, with truth used only for recording."""
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    arg=lambda name:LaunchConfiguration(name).perform(context)
    root=Path(arg('stage1_root')).resolve();share=Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    sys.path.insert(0,str(root/'sa_srm_mpc_ros/tools'))
    from scene1_geometry import models, validate_geometry
    validate_geometry(root/'sa_srm_mpc_gazebo/maps/scene1.txt')
    names=models(arg('scenario'))
    forwarded={name:arg(name) for name in ('stage1_root','world','spawn_x','spawn_y','spawn_yaw',
        'goal_x','goal_y','dry_run','shadow_mode','gui','speed_limit','solve_budget','trace_path','gazebo_seed')}
    forwarded.update(perception_mode='lidar_scene',observation_models=','.join(names),avoidance_topics='')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/r1_isolated.launch.py')),
            launch_arguments=forwarded.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/lidar_detection.launch.py')),
            launch_arguments={'stage2_root':str(root),'config':arg('lidar_config'), **{k:arg(k) for k in ('scan_noise_std','scan_delay','scan_seed')}}.items()),
        TimerAction(period=2./float(os.environ['CASTOR_EXP_RTF']),actions=[ExecuteProcess(cmd=[sys.executable,
            str(root/'sa_srm_mpc_ros/tools/scene1_obstacles.py'),'--scene',arg('scenario'),'--trial-spec',arg('trial_spec')],output='screen')]),
    ]


def generate_launch_description():
    share=Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    defaults={'gazebo_seed':'1','trial_spec':'','scan_noise_std':'0.0','scan_delay':'0.0','scan_seed':'1','scenario':'mixed','world':str(share/'worlds/scene1.world'),
        'lidar_config':str(share/'config/lidar_wall_dynamic.yaml'),
        'spawn_x':'0.0','spawn_y':'-1.0','spawn_yaw':'1.5707963267948966',
        'goal_x':'0.0','goal_y':'4.0','speed_limit':'0.28','solve_budget':'0.15',
        'trace_path':'','gui':'false','dry_run':'true','shadow_mode':'true'}
    return LaunchDescription([DeclareLaunchArgument('stage1_root'),
        *(DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()),OpaqueFunction(function=setup)])
