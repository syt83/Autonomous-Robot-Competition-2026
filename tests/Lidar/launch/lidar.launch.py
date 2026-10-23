"""YDLIDAR X4 Pro 드라이버 실행.

사용:
  ros2 launch robot_bringup lidar.launch.py
  ros2 launch robot_bringup lidar.launch.py port:=/dev/ttyUSB1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('robot_bringup'), 'config', 'ydlidar_x4_pro.yaml')

    params_file = LaunchConfiguration('params_file')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='YDLIDAR 파라미터 파일'),
        DeclareLaunchArgument('port', default_value='/dev/ttyUSB0',
                              description='라이다 시리얼 포트'),
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            emulate_tty=True,
            parameters=[params_file, {'port': port}],
        ),
    ])
