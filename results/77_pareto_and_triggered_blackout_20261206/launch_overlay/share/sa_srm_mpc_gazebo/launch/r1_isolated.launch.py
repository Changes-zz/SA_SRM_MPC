"""Isolated R1 experiment with the existing lease-aware simulated drive."""
import os
from pathlib import Path
import shutil
import tempfile
import re
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    dry = arg('dry_run').lower()
    shadow = arg('shadow_mode').lower()
    if dry not in ('true', 'false') or shadow not in ('true', 'false'):
        raise ValueError('dry_run and shadow_mode must be true or false')
    if shadow == 'true' and dry == 'false':
        raise ValueError('shadow runs must keep the wheel dry-run enabled')
    share = Path(get_package_share_directory('dynamic_obstacles_sim'))
    world_path = Path(arg('world')).expanduser() if arg('world') else share / 'gazebo/dynamic_obstacles_empty.world'
    world_path = world_path.resolve(strict=True)
    if not world_path.is_file():
        raise ValueError(f'world must be a file: {world_path}')
    gazebo = Path(get_package_share_directory('gazebo_ros'))
    clock_config = Path(__file__).resolve().parents[1]/'gazebo_clock.yaml'
    plugin = os.environ['CASTOR_EXP_GAZEBO_PLUGIN_PATH'] + os.pathsep + os.environ.get('GAZEBO_PLUGIN_PATH', '')
    resource = os.pathsep.join(filter(None, [os.environ.get('GAZEBO_RESOURCE_PATH', ''), '/usr/share/gazebo-11']))
    os.environ['GAZEBO_PLUGIN_PATH'], os.environ['GAZEBO_RESOURCE_PATH'] = plugin, resource
    temp = tempfile.TemporaryDirectory(prefix='sa_r1_isolated_')
    shutil.copytree(share / 'meshes', Path(temp.name) / 'meshes')
    robot = (share / 'urdf/fael_jackal.urdf').read_text().replace(
        'package://dynamic_obstacles_sim/', f'file://{temp.name}/')
    old = 'filename="libgazebo_ros_diff_drive.so">'
    if robot.count(old) != 1:
        raise RuntimeError('expected one Jackal drive')
    robot = robot.replace(old, f'filename="libsa_lease_diff_drive.so"><lease_dry_run>{dry}</lease_dry_run>')
    models = [name.strip() for name in arg('observation_models').split(',') if name.strip()]
    if models:
        if len(set(models)) != len(models) or any(not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', n) for n in models):
            raise ValueError('invalid observation model names')
        tree = ET.parse(world_path)
        world = tree.getroot().find('world')
        plugin_element = ET.SubElement(world, 'plugin', name='stamped_observations', filename='libsa_stamped_observations.so')
        ET.SubElement(plugin_element, 'update_rate').text = '50.0'
        for name in models:
            ET.SubElement(plugin_element, 'model_name').text = name
        world_path = Path(temp.name) / 'stamped.world'
        tree.write(world_path, encoding='unicode', xml_declaration=True)
    predictors = []
    if arg('avoidance_topics'):
        expected = ','.join('/r3_predictor_' + name + '/distribution' for name in models)
        if arg('avoidance_topics') != expected:
            raise ValueError('avoidance_topics must match observation_models in order')
        cfg = yaml.safe_load((Path(arg('stage1_root')) / 'integration_config.yaml').read_text())
        for i, name in enumerate(models):
            predictors.append(Node(package='sa_srm_mpc_ros', executable='obstacle_prediction',
                name='r3_predictor_' + name, parameters=[{'use_sim_time': True,
                'stage2_root': arg('stage1_root'), 'model_name': name,
                'sample_period': float(cfg['model']['dt']), 'horizon': int(cfg['model']['horizon']),
                'observation_topic': '/sa_srm_mpc/observations/' + name,
                'observation_std': float(cfg['filter']['measurement_std']),
                'acceleration_std': float(cfg['filter']['acceleration_std']),
                'seed': int(cfg['simulation']['measurement_seed']) + i}], output='screen'))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda c: temp.cleanup() or [])])),
        SetEnvironmentVariable('GAZEBO_PLUGIN_PATH', plugin),
        SetEnvironmentVariable('GAZEBO_RESOURCE_PATH', resource),
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        SetEnvironmentVariable('GAZEBO_MODEL_PATH', '/usr/share/gazebo-11/models'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gazebo / 'launch/gazebo.launch.py')),
            launch_arguments={'world': str(world_path), 'gui': arg('gui'),
                              'server_required': 'true', 'params_file': str(clock_config), 'seed':arg('gazebo_seed')}.items()),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot, 'use_sim_time': True}], output='screen'),
        Node(package='gazebo_ros', executable='spawn_entity.py',
             arguments=['-topic', 'robot_description', '-entity', 'fael_jackal',
                        '-x', arg('spawn_x'), '-y', arg('spawn_y'),
                        '-z', '0.0655', '-Y', arg('spawn_yaw')], output='screen'),
        Node(package='sa_srm_mpc_ros', executable='odom_tf', parameters=[{'use_sim_time': True}], output='screen'),
        TimerAction(period=4./float(os.environ['CASTOR_EXP_RTF']), actions=[Node(package='sa_srm_mpc_ros', executable='safe_mpc_controller',
             parameters=[{'stage1_root': arg('stage1_root'), 'shadow_mode': shadow == 'true',
                          'command_speed_limit': float(arg('speed_limit')), 'solve_budget': float(arg('solve_budget')), 'goal_x': float(arg('goal_x')),
                          'position_tolerance': float(arg('position_tolerance')),
                          'goal_y': float(arg('goal_y')), 'odom_topic': arg('odom_topic'),
                          # Gazebo P3D publishes world-frame velocities despite the odom child frame.
                          'odom_velocity_frame': 'world',
                          'trace_path': arg('trace_path'), 'avoidance_topics': arg('avoidance_topics'),
                          'perception_mode': arg('perception_mode'), 'scene_topic': arg('scene_topic'),
                          'lidar_acceleration_std': float(arg('lidar_acceleration_std')),
                          'occluded_speed_limit': float(arg('occluded_speed_limit')),
                          'occlusion_hold_seconds': float(arg('occlusion_hold_seconds')),
                          'use_sim_time': True}], output='screen')]),
    ] + predictors


def generate_launch_description():
    defaults = {'gazebo_seed':'1','stage1_root': '', 'dry_run': 'true', 'shadow_mode': 'true',
                'speed_limit': '0.12', 'goal_x': '0.2', 'goal_y': '0.0',
                'world': '', 'spawn_x': '0.0', 'spawn_y': '0.0',
                'spawn_yaw': '0.0', 'trace_path': '', 'odom_topic': '/ground_truth/odom',
                'position_tolerance': '-1.0', 'observation_models': '', 'avoidance_topics': '', 'gui': 'false', 'solve_budget': '0.1',
                'perception_mode':'truth', 'scene_topic':'/sa_srm_mpc/perception/scene',
                'lidar_acceleration_std':'0.4', 'occluded_speed_limit':'0.25', 'occlusion_hold_seconds':'0.5'}
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
                              OpaqueFunction(function=setup)])
