"""Start predictors and the read-only SRM worker from Stage 4 configuration."""
from pathlib import Path
import re
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    root = Path(arg('project_root')).resolve()
    cfg = yaml.safe_load((root/'integration_config.yaml').read_text())
    names = [name.strip() for name in arg('obstacle_models').split(',')]
    if not names or len(set(names)) != len(names) or any(not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', name) for name in names):
        raise ValueError('obstacle_models must be unique ROS-safe model names')
    trace = arg('trace_path')
    if not trace or Path(trace).exists():
        raise ValueError('trace_path must be a new file')
    model, filtering = cfg['model'], cfg['filter']
    nodes = []
    topics = []
    for i, name in enumerate(names):
        node_name = 'r3_predictor_' + name
        topics.append('/' + node_name + '/distribution')
        nodes.append(Node(package='sa_srm_mpc_ros', executable='obstacle_prediction', name=node_name,
            parameters=[{'use_sim_time': True, 'stage2_root': str(root), 'model_name': name,
                         'sample_period': float(model['dt']), 'horizon': int(model['horizon']),
                         'observation_topic': '/sa_srm_mpc/observations/' + name,
                         'observation_std': float(filtering['measurement_std']),
                         'acceleration_std': float(filtering['acceleration_std']),
                         'seed': int(cfg['simulation']['measurement_seed'])+i}], output='screen'))
    nodes.append(Node(package='sa_srm_mpc_ros', executable='srm_shadow',
        parameters=[{'use_sim_time': True, 'project_root': str(root), 'trace_path': trace,
                     'obstacle_topics': topics}], output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('project_root'), DeclareLaunchArgument('trace_path'),
                              DeclareLaunchArgument('obstacle_models', default_value='dynamic_cylinder_00'),
                              OpaqueFunction(function=setup)])
