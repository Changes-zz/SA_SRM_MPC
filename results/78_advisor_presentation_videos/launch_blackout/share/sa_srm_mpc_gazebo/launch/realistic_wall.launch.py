"""Gazebo-only test of the real deployment path with encoder odom and Twist drive."""
from pathlib import Path
import math
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg=lambda k:LaunchConfiguration(k).perform(context)
    root=Path(arg('stage1_root')).resolve()
    share=Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    ros_share=Path(get_package_share_directory('sa_srm_mpc_ros'))
    sys.path.insert(0,str(root/'sa_srm_mpc_ros/tools'))
    from scene1_geometry import models,validate_geometry
    validate_geometry(root/'sa_srm_mpc_gazebo/maps/scene1.txt')
    x,y,yaw=(float(arg(k)) for k in ('spawn_x','spawn_y','spawn_yaw'))
    dx,dy=float(arg('goal_x'))-x,float(arg('goal_y'))-y
    goal=(math.cos(yaw)*dx+math.sin(yaw)*dy,-math.sin(yaw)*dx+math.cos(yaw)*dy)
    base={k:arg(k) for k in ('world','spawn_x','spawn_y','spawn_yaw','gui','effective_wheel_separation')}
    base.update(observation_models=','.join(models(arg('scenario'))))
    deployment={k:arg(k) for k in ('stage1_root','lidar_config','trace_path','speed_limit',
                                  'scan_noise_std','scan_delay','scan_seed')}
    deployment.update(use_sim_time='true',fixed_frame='odom',odom_topic='/odom',
        odom_velocity_frame='child',scan_topic='/jackal/velodyne/scan',
        goal_x=str(goal[0]),goal_y=str(goal[1]),shadow_mode='false',drive_enabled='true',
        operator_confirmed='true',estop_available='true')
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/standard_drive_world.launch.py')),
            launch_arguments=base.items()),
        # Encoder odometry starts at the spawn pose, expressed as its own origin.
        Node(package='tf2_ros',executable='static_transform_publisher',arguments=[
            '--x',str(x),'--y',str(y),'--yaw',str(yaw),'--frame-id','world','--child-frame-id','odom']),
        ExecuteProcess(cmd=['ros2','topic','pub','-r','20','/emergency_stop','std_msgs/msg/Bool','{data: false}'],output='log'),
        TimerAction(period=2.,actions=[ExecuteProcess(cmd=[sys.executable,
            str(root/'sa_srm_mpc_ros/tools/scene1_obstacles.py'),'--scene',arg('scenario')],output='screen')]),
        TimerAction(period=4.,actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(ros_share/'launch/real_dryrun.launch.py')),
            launch_arguments=deployment.items())]),
    ]


def generate_launch_description():
    share=Path(get_package_share_directory('sa_srm_mpc_gazebo'))
    defaults={'effective_wheel_separation':'0.37559','scenario':'mixed','world':str(share/'worlds/scene1.world'),
        'lidar_config':str(share/'config/lidar_real.yaml'), 'trace_path':'','speed_limit':'0.3',
        'spawn_x':'0.0','spawn_y':'-1.0','spawn_yaw':str(math.pi/2),'goal_x':'0.0','goal_y':'4.0',
        'gui':'false','scan_noise_std':'0.01','scan_delay':'0.0','scan_seed':'4701'}
    return LaunchDescription([DeclareLaunchArgument('stage1_root'),
        *(DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()),OpaqueFunction(function=setup)])
