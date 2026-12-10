"""Independent simulation fixture for testing the real deployment interfaces."""
import os
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg=lambda k:LaunchConfiguration(k).perform(context)
    from sa_srm_mpc_ros.deployment import require_deployment
    require_deployment('sim',False,True,.3,False,False,os.environ)
    source=Path(get_package_share_directory('dynamic_obstacles_sim'))
    gazebo=Path(get_package_share_directory('gazebo_ros'))
    ours=Path(get_package_share_directory('sa_srm_mpc_ros'))
    temp=tempfile.TemporaryDirectory(prefix='sa_standard_drive_')
    shutil.copytree(source/'meshes',Path(temp.name)/'meshes')
    robot=ET.fromstring((source/'urdf/fael_jackal.urdf').read_text().replace(
        'package://dynamic_obstacles_sim/',f'file://{temp.name}/'))
    drive=robot.find(".//plugin[@name='fael_jackal_drive']")
    ET.SubElement(drive,'odometry_source').text='0'
    # Optional fixture-only effective track. Keep the physical width by default;
    # the 0.64 m diagnostic calibration did not pass physical clearance.
    for separation in drive.findall('wheel_separation'):
        separation.text=arg('effective_wheel_separation')
    drive.find('publish_odom_tf').text='true'
    drive.find('publish_wheel_tf').text='false'
    ET.SubElement(drive.find('ros'),'remapping').text='cmd_vel:=/cmd_vel'
    ET.SubElement(drive.find('ros'),'remapping').text='odom:=/odom'
    world=ET.parse(Path(arg('world')).resolve(strict=True))
    observer=ET.SubElement(world.getroot().find('world'),'plugin',name='stamped_observations',filename='libsa_stamped_observations.so')
    ET.SubElement(observer,'update_rate').text='50.0'
    for name in arg('observation_models').split(','):ET.SubElement(observer,'model_name').text=name
    world_path=Path(temp.name)/'world.sdf';world.write(world_path,encoding='unicode')
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda c:temp.cleanup() or [])])),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH',str(Path(get_package_prefix('sa_srm_mpc_gazebo'))/'lib')+os.pathsep+os.environ.get('GAZEBO_PLUGIN_PATH','')),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI',''),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo/'launch/gazebo.launch.py')),
            launch_arguments={'world':str(world_path),'gui':arg('gui'),'server_required':'true',
                              'params_file':str(ours/'config/gazebo_clock.yaml')}.items()),
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{
            'robot_description':ET.tostring(robot,encoding='unicode'),'use_sim_time':True}]),
        Node(package='gazebo_ros',executable='spawn_entity.py',arguments=[
            '-topic','robot_description','-entity','fael_jackal','-z','0.0655',
            '-x',arg('spawn_x'),'-y',arg('spawn_y'),'-Y',arg('spawn_yaw')]),
    ]


def generate_launch_description():
    return LaunchDescription([*(DeclareLaunchArgument(k,default_value=v) for k,v in {
        'world':'','spawn_x':'0.0','spawn_y':'-1.0','spawn_yaw':'1.5707963267948966',
        'effective_wheel_separation':'0.37559','gui':'false','observation_models':'r3_a,r3_static'}.items()),OpaqueFunction(function=setup)])
