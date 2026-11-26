from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_node(context):
    config = LaunchConfiguration('config').perform(context)
    parameters = []
    if config:
        path = Path(config).expanduser()
        if not path.is_file() and path.name == config:
            share = Path(FindPackageShare('gnss_fix').perform(context))
            path = share / 'config' / config
        if not path.is_file():
            raise FileNotFoundError(f'GNSS parameter file not found: {path}')
        parameters.append(str(path))

    overrides = {}
    for name, convert in (
        ('port', str), ('baud', int), ('frame_id', str), ('velocity_frame_id', str)
    ):
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = convert(value)
    parameters.append(overrides)

    return [
        Node(
            package='gnss_fix',
            executable='gnss_fix_node',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=parameters,
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config', default_value='',
            description='Installed config filename or a path to a ROS parameter YAML file.',
        ),
        DeclareLaunchArgument('namespace', default_value='', description='ROS namespace.'),
        DeclareLaunchArgument('port', default_value='', description='Receiver device path.'),
        DeclareLaunchArgument('baud', default_value='', description='Serial baud rate.'),
        DeclareLaunchArgument('frame_id', default_value='', description='GNSS antenna frame.'),
        DeclareLaunchArgument(
            'velocity_frame_id', default_value='', description='Local ENU velocity frame.',
        ),
        OpaqueFunction(function=launch_node),
    ])
