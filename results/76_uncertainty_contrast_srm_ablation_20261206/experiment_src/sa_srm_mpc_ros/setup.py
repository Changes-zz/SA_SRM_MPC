from setuptools import setup
from glob import glob

package_name = 'sa_srm_mpc_ros'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml']),
                  ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
                  ('share/' + package_name + '/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='SA-SRM-MPC contributors', maintainer_email='maintainer@example.com',
      description='R0 isolated Stage 1 MPC ROS 2 safety adapter', license='Unspecified',
      entry_points={'console_scripts': ['lease_to_cmd_vel = sa_srm_mpc_ros.lease_to_cmd_vel:main', 'safe_mpc_controller = sa_srm_mpc_ros.node:main', 'odom_tf = sa_srm_mpc_ros.odom_tf:main', 'obstacle_prediction = sa_srm_mpc_ros.obstacle_prediction_node:main', 'lidar_obstacle_bridge = sa_srm_mpc_ros.lidar_obstacle_bridge:main', 'srm_shadow = sa_srm_mpc_ros.srm_shadow_node:main',
                                      'lidar_perception_visualizer = sa_srm_mpc_ros.lidar_perception_visualizer:main',
                                      'exploration_visualizer = sa_srm_mpc_ros.exploration_visualizer:main']})
