from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stage1_root', description='Absolute path to the original SA-SRM-MPC root'),
        DeclareLaunchArgument('goal_x', default_value='5.0'),
        DeclareLaunchArgument('goal_y', default_value='3.0'),
        Node(package='sa_srm_mpc_ros', executable='safe_mpc_controller', output='screen',
             parameters=[{'stage1_root': LaunchConfiguration('stage1_root'),
                          'goal_x': LaunchConfiguration('goal_x'), 'goal_y': LaunchConfiguration('goal_y'),
                          'use_sim_time': True}])])
