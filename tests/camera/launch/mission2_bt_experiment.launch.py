"""Opt-in launch for the separate Mission 2 BT/Kalman/MPPI runtime experiment.

This never launches the Mission 1 drive_node. Motion remains locked unless the
operator explicitly sets allow_motion:=true and then calls the enable service.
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
    gripper = Node(
        package='cube_perception',
        executable='gripper_node',
        name='gripper_node',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('use_gripper')),
        parameters=[_share('cube_perception', 'config', 'gripper.yaml'),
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
    controller = Node(
        package='cube_perception',
        executable='mission2_bt_experiment_node',
        name='mission2_bt_experiment_node',
        output='screen',
        emulate_tty=True,
        parameters=[_share('robot_navigation', 'config', 'mission2_bt_experiment.yaml'),
                    {'allow_motion': LaunchConfiguration('allow_motion')}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('motor_port', default_value=OPENCR_PORT),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_gripper', default_value='true'),
        DeclareLaunchArgument('gripper_hardware', default_value='true'),
        DeclareLaunchArgument('allow_motion', default_value='false',
                              description='Keep false for visualization/wheels-up tests; true only after explicit safety review'),
        robot, camera, gripper, mux, controller,
    ])
