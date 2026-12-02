"""NOVA control node (one per limb group / Pi: lower body by default, upper body on its own Pi).

    ros2 launch nova_control nova_control.launch.py
    ros2 launch nova_control nova_control.launch.py config_file:=/path/to/other.yaml
    ros2 launch nova_control nova_control.launch.py config_file:=<upper.yaml> namespace:=/nova/upper

Topics and services live under the namespace: /nova (default) -> /nova/actions,
/nova/observations, /nova/control/<service>. Tools pick the instance with  NOVA_NS=/nova/upper.

The default config is the one in the SOURCE tree (~/jp_ws/src/nova_control/config), so edits
take effect after a restart without rebuilding.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DEFAULT_CONFIG = os.path.expanduser('~/jp_ws/src/nova_control/config/nova_robot.yaml')


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=DEFAULT_CONFIG,
                              description='robot definition yaml'),
        DeclareLaunchArgument('namespace', default_value='/nova',
                              description='ROS namespace of this instance (/nova = lower body)'),
        DeclareLaunchArgument('allow_full_strength', default_value='false',
                              description='true = enable may use a full_strength config (robot, not bench)'),
        Node(
            package='nova_control',
            executable='nova_control_node',
            name='control',
            namespace=LaunchConfiguration('namespace'),
            parameters=[{'config_file': LaunchConfiguration('config_file'),
                         'allow_full_strength': ParameterValue(LaunchConfiguration('allow_full_strength'),
                                                               value_type=bool)}],
            output='screen',
            emulate_tty=True,
            # give shutdown() time to send STOP to every motor
            sigterm_timeout='5',
        ),
    ])
