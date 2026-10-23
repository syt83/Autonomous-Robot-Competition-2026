"""속도 명령 중재기 실행 (공용, 팀 검토 필요).

입력: /cmd_vel_nav (B 주행 노드), /cmd_vel_grasp (grasp_sequencer)
출력: /cmd_vel

주의: Jazzy의 twist_mux와 turtlebot3 노드가 Twist / TwistStamped 중 무엇을 쓰는지
팀에서 맞춰야 한다. 형식이 다르면 /cmd_vel을 구독해도 로봇이 움직이지 않는다.
  ros2 topic info /cmd_vel -v   로 양쪽 타입을 확인할 것.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('robot_bringup'), 'config', 'twist_mux.yaml')

    return LaunchDescription([
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[params],
            remappings=[('cmd_vel_out', '/cmd_vel')],
        ),
    ])
