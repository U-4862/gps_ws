"""启动 gps_ws 的简易 Gazebo Classic 仿真。

用法（先 source 环境，见 scripts/sim_env.sh）：
    ros2 launch gps_sim gps_sim.launch.py            # 带 gzclient 界面
    ros2 launch gps_sim gps_sim.launch.py gui:=false # 纯服务端/无界面
    ros2 launch gps_sim gps_sim.launch.py odom_topic:=/odom_corrected
"""

import os
import subprocess
import tempfile

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _build_sdf(pkg_share, odom_topic, imu_topic, motion_model):
    """xacro -> URDF -> SDF（Gazebo 的 spawn 接口要 SDF，顺便把插件一起带过去）。"""
    xacro_file = os.path.join(pkg_share, 'urdf', 'gps_bot.urdf.xacro')
    robot_description = subprocess.check_output(
        ['xacro', xacro_file,
         f'odom_topic:={odom_topic}',
         f'imu_topic:={imu_topic}',
         f'motion_model:={motion_model}']
    ).decode()

    tmp_urdf = tempfile.NamedTemporaryFile(
        mode='w', suffix='.urdf', prefix='gps_bot_', delete=False)
    tmp_urdf.write(robot_description)
    tmp_urdf.close()

    sdf_xml = subprocess.check_output(['gz', 'sdf', '-p', tmp_urdf.name]).decode()
    sdf_path = tmp_urdf.name[:-len('.urdf')] + '.sdf'
    with open(sdf_path, 'w') as f:
        f.write(sdf_xml)

    return robot_description, sdf_path, tmp_urdf.name


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('gps_sim')
    world = os.path.join(pkg_share, 'world', 'gps_sim.world')

    gui = LaunchConfiguration('gui').perform(context)
    odom_topic = LaunchConfiguration('odom_topic').perform(context)
    imu_topic = LaunchConfiguration('imu_topic').perform(context)
    motion_model = LaunchConfiguration('motion_model').perform(context)

    robot_description, sdf_path, _ = _build_sdf(
        pkg_share, odom_topic, imu_topic, motion_model)

    gzserver = ExecuteProcess(
        cmd=['gzserver', '--verbose',
             '-s', 'libgazebo_ros_init.so',
             '-s', 'libgazebo_ros_factory.so',
             world],
        output='screen',
    )

    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        condition=IfCondition(gui),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # gzserver 起服务需要一点时间，等服务就绪再 spawn
    spawn_robot = TimerAction(period=4.0, actions=[Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-file', sdf_path, '-entity', 'gps_bot',
                   '-x', '0.0', '-y', '0.0', '-z', '0.13',
                   '-timeout', '60'],
        output='screen',
    )])

    return [gzserver, gzclient, robot_state_publisher, spawn_robot]


def generate_launch_description():
    # 常见坑：忘了 source sim_env.sh 时，gzserver 已经起来了才发现插件找不到。
    # 这里提前检查，报一个能照着做的错。
    try:
        get_package_share_directory('gazebo_ros')
    except PackageNotFoundError:
        raise RuntimeError(
            '找不到 gazebo_ros。请先 source src/gps_sim/scripts/sim_env.sh，'
            '或直接用 src/gps_sim/scripts/run_sim.sh 启动。')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='是否启动 gzclient 图形界面'),
        DeclareLaunchArgument('odom_topic', default_value='/odom',
                              description='里程计话题（喂 gps_node 时改成 /odom_corrected）'),
        DeclareLaunchArgument('imu_topic', default_value='/livox/imu',
                              description='IMU 话题（与 gps_node 默认一致）'),
        DeclareLaunchArgument('motion_model', default_value='diff',
                              description='diff=差速轮 / planar=全向平移（喂 gps_pp_test 用 planar）'),
        OpaqueFunction(function=_launch_setup),
    ])
