"""NOVA simulator: the real controller + simulated motors, same topics as nova_control.

    export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST     # ALWAYS: never mix with the robot
    ros2 launch nova_sim nova_sim.launch.py                               # bench config move_medium.yaml
    ros2 launch nova_sim nova_sim.launch.py config_file:=$HOME/jp_ws/state/move_policy.yaml
    ros2 launch nova_sim nova_sim.launch.py config_file:=<upper.yaml> namespace:=/nova/upper
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=os.path.expanduser('~/jp_ws/state/move_medium.yaml')),
        DeclareLaunchArgument('namespace', default_value='/nova'),
        LogInfo(msg=['nova_sim: ROS_DOMAIN_ID=', EnvironmentVariable('ROS_DOMAIN_ID', default_value='0 (!! use 77)')]),
        Node(package='nova_sim', executable='nova_sim_node', name='control',
             namespace=LaunchConfiguration('namespace'),
             parameters=[{'config_file': LaunchConfiguration('config_file')}],
             output='screen', emulate_tty=True),
    ])
