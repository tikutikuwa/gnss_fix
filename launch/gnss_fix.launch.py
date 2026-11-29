from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.utilities import make_namespace_absolute, prefix_namespace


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

    namespace = LaunchConfiguration('namespace').perform(context)
    actions = [
        Node(
            package='gnss_fix',
            executable='gnss_fix_node',
            namespace=namespace,
            output='screen',
            parameters=parameters,
        )
    ]
    bag_output = LaunchConfiguration('bag_output').perform(context)
    if bag_output:
        path = Path(bag_output).expanduser().absolute()
        path.parent.mkdir(parents=True, exist_ok=True)
        base_namespace = context.launch_configurations.get('ros_namespace')
        topic_prefix = make_namespace_absolute(prefix_namespace(base_namespace, namespace))
        topic_prefix = (topic_prefix or '').rstrip('/')
        topics = [
            f'{topic_prefix}/{topic}' for topic in (
                'gnss', 'gnss/fix', 'gnss/clas', 'gnss/best',
                'gnss/velocity', 'gnss/time_reference',
            )
        ]
        topics.append('/diagnostics')
        actions.append(ExecuteProcess(
            cmd=[
                'ros2', 'bag', 'record', '--storage', 'mcap', '--disable-keyboard-controls',
                '--output', str(path), '--topics', *topics,
            ],
            output='screen',
            on_exit=[Shutdown(reason='GNSS bag recorder exited')],
        ))
    return actions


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
        DeclareLaunchArgument(
            'bag_output', default_value='',
            description='Directory for an MCAP recording of GNSS topics and diagnostics.',
        ),
        OpaqueFunction(function=launch_node),
    ])
