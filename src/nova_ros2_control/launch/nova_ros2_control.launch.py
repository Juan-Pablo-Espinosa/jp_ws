"""NOVA lower body through ros2_control (alternative to nova_control.launch.py - never both).

    ros2 launch nova_ros2_control nova_ros2_control.launch.py
        [config_file:=...] [auto_arm:=true|false]

Starts robot_state_publisher (URDF generated from nova_robot.yaml), controller_manager with the
NOVA hardware component INACTIVE (motors disabled), joint_state_broadcaster (active) and
position_controller (loaded, inactive). Operating it:

    ros2 control set_hardware_component_state nova active     # enable -> soft start -> ACTIVE
    ros2 control switch_controllers --activate position_controller
    ros2 topic pub /position_controller/commands std_msgs/msg/Float64MultiArray ...
    ros2 control set_hardware_component_state nova inactive   # disable (limp)

Calibration and leadscrew zeroing are done with the stand-alone node (novactl), not here.
"""
import importlib.machinery
import os
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

DEFAULT_CONFIG = os.path.expanduser('~/jp_ws/src/nova_control/config/nova_robot.yaml')


def _generator():
    path = os.path.join(get_package_prefix('nova_ros2_control'), 'lib', 'nova_ros2_control',
                        'nova_description')
    return importlib.machinery.SourceFileLoader('nova_description', path).load_module()


def _setup(context):
    cfg = LaunchConfiguration('config_file').perform(context)
    auto_arm = LaunchConfiguration('auto_arm').perform(context).lower() in ('1', 'true', 'yes')
    gen = _generator()
    description = gen.urdf(cfg, auto_arm)
    joints = [j[0] for j in gen.load(cfg)]
    controllers = os.path.join(get_package_share_directory('nova_ros2_control'), 'config',
                               'controllers.yaml')
    # position_controller parameters with the joint list taken from nova_robot.yaml
    # (one fixed file per user, rewritten at every launch)
    pc_params = os.path.join(tempfile.gettempdir(), 'nova_position_controller_%d.yaml' % os.getuid())
    with open(pc_params, 'w') as f:
        f.write('position_controller:\n  ros__parameters:\n    interface_name: position\n'
                '    joints: [%s]\n' % ', '.join(joints))
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers],
             remappings=[('~/robot_description', '/robot_description')],
             output='screen', emulate_tty=True,
             sigterm_timeout='5'),  # time to send STOP to every motor
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster'], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['position_controller', '--inactive',
                        '--param-file', pc_params], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=DEFAULT_CONFIG),
        DeclareLaunchArgument('auto_arm', default_value='true',
                              description='go ACTIVE automatically after the soft start'),
        OpaqueFunction(function=_setup),
    ])
