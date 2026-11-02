"""Mission 2 integration launch: shared cube camera + gripper + dedicated strategy node.

Motion is fail-stopped unless a validated PointStamped is published on
/perception/boundary in base_link coordinates. No Mission 1 return-home controller
is launched or called.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


OPENCR_PORT = '/dev/serial/by-id/usb-ROBOTIS_OpenCR_Virtual_ComPort_in_FS_Mode_FFFFFFFEFFFF-if00'


def _share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def generate_launch_description():
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('robot_navigation', 'launch', 'robot.launch.py')),
        launch_arguments={
            'use_drive': 'false',
            'motor_port': LaunchConfiguration('motor_port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
        }.items(),
    )
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('cube_perception', 'launch', 'cube.launch.py')))
    mission2 = Node(
        package='cube_perception',
        executable='mission2_node',
        name='mission2_node',
        output='screen',
        emulate_tty=True,
        parameters=[_share('robot_navigation', 'config', 'mission2.yaml')],
    )
    gripper = Node(
        package='cube_perception',
        executable='gripper_node',
        name='gripper_node',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('use_gripper')),
        parameters=[_share('cube_perception', 'config', 'gripper.yaml'),
                    _share('cube_perception', 'config', 'gripper_mission2.yaml'),
                    {'hardware': LaunchConfiguration('gripper_hardware')}],
    )
    mux = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[_share('cube_perception', 'config', 'twist_mux.yaml')],
        remappings=[('cmd_vel_out', 'cmd_vel')],
    )
    return LaunchDescription([
        DeclareLaunchArgument('motor_port', default_value=OPENCR_PORT),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_gripper', default_value='true'),
        DeclareLaunchArgument('gripper_hardware', default_value='true'),
        robot, camera, mission2, gripper, mux,
    ])
