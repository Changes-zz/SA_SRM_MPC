"""Explicit deployment policy shared by the controller and lease adapter."""
import math
from urllib.parse import urlparse


def require_deployment(deployment, shadow, sim_time, speed_limit, operator_confirmed,
                       estop_available, environ):
    if deployment not in ('sim', 'real') or type(shadow) is not bool:
        raise ValueError('deployment must be sim/real and shadow_mode must be boolean')
    if deployment == 'real':
        if not math.isfinite(speed_limit) or not 0 < speed_limit <= .3:
            raise ValueError('real deployment requires speed limit in (0, 0.3] m/s')
        if not shadow and (operator_confirmed is not True or estop_available is not True):
            raise ValueError('real motion requires operator_confirmed and estop_available')
        return
    if not shadow:
        uri = urlparse(environ.get('GAZEBO_MASTER_URI', ''))
        if (not sim_time or environ.get('ROS_LOCALHOST_ONLY') != '1' or
                environ.get('ROS_DOMAIN_ID', '') not in {str(n) for n in range(228, 233)} or
                uri.scheme != 'http' or uri.hostname not in ('127.0.0.1', 'localhost')):
            raise ValueError('motion requires isolated local Gazebo and simulation time')
