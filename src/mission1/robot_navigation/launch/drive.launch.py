"""LiDAR 반응형 주행 노드 실행.

출력: /cmd_vel_nav (twist_mux 입력)

사용:
  ros2 launch robot_navigation drive.launch.py
  ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: true}"    # 출발
  ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: false}"   # 정지
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('robot_navigation'), 'config', 'drive.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='drive_node 파라미터 파일'),
        Node(
            package='robot_navigation',
            executable='drive_node',
            name='drive_node',
            output='screen',
            emulate_tty=True,
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
