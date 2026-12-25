from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    live_arg = DeclareLaunchArgument(
        'live',
        default_value='false',
        description='true 时打开串口直控底盘，false 为 dry-run 只打印',
    )
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
        description='底盘串口设备路径',
    )
    max_stick_arg = DeclareLaunchArgument(
        'max_stick',
        default_value='60.0',
        description='摇杆满偏对应的基础摇杆量（满量程 ±150）',
    )
    device_id_arg = DeclareLaunchArgument(
        'device_id',
        default_value='0',
        description='joy_node 手柄设备号（/dev/input/js<id>）',
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        parameters=[{
            'device_id': ParameterValue(LaunchConfiguration('device_id'), value_type=int),
            'deadzone': 0.05,
            'autorepeat_rate': 100.0,
            'coalesce_interval_ms': 1,
        }],
        output='screen',
    )

    xbox_node = Node(
        package='gps',
        executable='xbox_node',
        name='xbox_node',
        parameters=[{
            'live': ParameterValue(LaunchConfiguration('live'), value_type=bool),
            'port': LaunchConfiguration('port'),
            'max_stick': ParameterValue(LaunchConfiguration('max_stick'), value_type=float),
        }],
        output='screen',
    )

    return LaunchDescription([
        live_arg,
        port_arg,
        max_stick_arg,
        device_id_arg,
        joy_node,
        xbox_node,
    ])
