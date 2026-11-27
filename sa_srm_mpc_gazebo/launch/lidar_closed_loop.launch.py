"""Isolated Gazebo lidar-control experiment; dry-run and shadow by default."""
from pathlib import Path
import importlib.util
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def setup(context):
    arg=lambda name:LaunchConfiguration(name).perform(context)
    root=Path(arg('stage1_root')).resolve(); share=Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    scene=arg('scene')
    if scene not in ('crossing','dual','mixed'):raise ValueError('scene must be crossing, dual or mixed')
    mode='crossing' if scene=='mixed' else scene
    models=('r3_a','r3_b') if mode=='dual' else ('r3_a',)
    if scene=='mixed':models+=('r3_static',)
    geometry_spec=importlib.util.spec_from_file_location('r3_scene_geometry',root/'sa_srm_mpc_ros/tools/r3_scene_geometry.py')
    geometry=importlib.util.module_from_spec(geometry_spec);geometry_spec.loader.exec_module(geometry)
    geometry.validate_geometry(mode, (1.65,.6,.2) if scene=='mixed' else None)
    cmd=[sys.executable,str(root/'sa_srm_mpc_ros/tools/r3_gazebo_obstacles.py'),'--scene',mode,'--seconds','3600','--physical-collision']
    if scene=='mixed':cmd.extend(['--static-cylinder','1.65','0.6','0.2'])
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/r1_isolated.launch.py')),
                launch_arguments={'stage1_root':str(root),'dry_run':arg('dry_run'),'shadow_mode':arg('shadow_mode'),
                'gui':arg('gui'),'goal_x':arg('goal_x'),'goal_y':arg('goal_y'),'speed_limit':arg('speed_limit'),
                'world':arg('world'),'spawn_x':arg('spawn_x'),'spawn_y':arg('spawn_y'),'spawn_yaw':arg('spawn_yaw'),
                'solve_budget':arg('solve_budget'),'trace_path':arg('trace_path'),
                'observation_models':','.join(models),'avoidance_topics':'','perception_mode':'lidar_scene'}.items()),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/lidar_detection.launch.py')),
                launch_arguments={'stage2_root':str(root)}.items()),
            TimerAction(period=2.,actions=[ExecuteProcess(cmd=cmd,output='screen')]),
            Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'config/r3_demo.rviz')],
                 parameters=[{'use_sim_time':True}],output='screen',condition=IfCondition(LaunchConfiguration('rviz')))]


def generate_launch_description():
    defaults={'stage1_root':'','scene':'crossing','dry_run':'true','shadow_mode':'true','gui':'false','rviz':'false',
              'world':'','spawn_x':'0.0','spawn_y':'0.0','spawn_yaw':'0.0',
              'goal_x':'2.0','goal_y':'0.0','speed_limit':'0.4','solve_budget':'0.15','trace_path':''}
    return LaunchDescription([*(DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()),OpaqueFunction(function=setup)])
