"""카메라 큐브 접근 + LiDAR 주행을 같이 시험하는 launch (Pi에서 실행).

  robot_navigation/robot.launch.py (use_drive:=false)  모터 /odom, 라이다 /scan
  drive_node        벽 따라가기 탐색·복귀        → cmd_vel_nav
  cube.launch.py    카메라 드라이버 + cube_node   → /perception/cube
  approach_node     큐브가 1.2 m 안에 확정되면 큐브까지 간다 → cmd_vel_approach
  twist_mux         approach(50) > navigation(10) → /cmd_vel

B 파트 파일은 고치지 않는다. 주행 노드를 직접 띄우는 이유는 출력을 /cmd_vel 대신 cmd_vel_nav로 내보내
twist_mux에 넣기 위해서다. 같이 쓰는 방식이 정해지면 robot_bringup으로 옮긴다.

사용:
  ros2 launch cube_perception mission_test.launch.py
  출발: scripts/mission_start.sh   정지: scripts/mission_stop.sh
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
    drive = Node(
        package='robot_navigation',
        executable='drive_node',
        name='drive_node',
        output='screen',
        emulate_tty=True,
        parameters=[_share('robot_navigation', 'config', 'drive.yaml'), {'use_stamped': True}],
    )
    cube = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('cube_perception', 'launch', 'cube.launch.py')))
    approach = Node(
        package='cube_perception',
        executable='approach_node',
        name='approach_node',
        output='screen',
        emulate_tty=True,
        parameters=[_share('cube_perception', 'config', 'approach.yaml')],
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
        # ttyACM 번호는 꽂는 순서에 따라 바뀐다. 2026-10-27 Pi에서 ttyACM0은 다른 USB 시리얼 장치(1a86),
        # OpenCR은 ttyACM1이었다. 번호 대신 by-id 경로를 쓴다.
        DeclareLaunchArgument('motor_port', default_value=OPENCR_PORT),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        robot, drive, cube, approach, mux,
    ])
