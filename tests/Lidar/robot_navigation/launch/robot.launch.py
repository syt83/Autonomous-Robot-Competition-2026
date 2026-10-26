"""모터 + 라이다 + 주행 노드를 한 번에 실행 (Pi에서 실행).

  turtlebot3_node           OpenCR 통신, /cmd_vel → 모터       (use_motor)
  ydlidar_ros2_driver_node  YDLIDAR X4 Pro, /scan              (use_lidar)
  drive_node                /scan → /cmd_vel (TwistStamped)    (use_drive)

TurtleBot3 공식 bringup(robot.launch.py)은 LDS 라이다 기준이라 YDLIDAR를 켜 주지 않으므로 따로 묶었다.
twist_mux가 아직 없어서 drive_node 출력을 /cmd_vel로 바로 보낸다.
TODO(B): twist_mux, 카메라를 넣고 src/robot_bringup으로 옮긴다.

사용:
  ros2 launch robot_navigation robot.launch.py
  ros2 launch robot_navigation robot.launch.py use_drive:=false     # 주행 노드는 노트북에서 돌릴 때
  ros2 launch robot_navigation robot.launch.py lidar_port:=/dev/ttyUSB1 motor_port:=/dev/ttyACM1

출발 (drive_node는 시작 신호 전까지 움직이지 않는다):
  ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: true}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def _nodes(context):
    arg = lambda name: context.launch_configurations[name]  # noqa: E731
    on = lambda name: arg(name).lower() in ('true', '1')  # noqa: E731
    nodes = []

    # 켜는 노드의 패키지만 찾는다. turtlebot3, ydlidar가 없는 노트북에서도
    # use_motor:=false use_lidar:=false로 실행할 수 있게 하기 위해서다.
    if on('use_motor'):
        # Day 1에 쓴 명령과 같다: turtlebot3_ros -i <포트> --params-file burger.yaml -p namespace:=""
        # namespace를 빈 값으로 넣지 않으면 예외가 났던 이력이 있다 (day1/motor/README.md).
        nodes.append(Node(
            package='turtlebot3_node',
            executable='turtlebot3_ros',
            output='screen',
            arguments=['-i', arg('motor_port')],
            parameters=[arg('tb3_params') or _share('turtlebot3_bringup', 'param', 'burger.yaml'),
                        {'namespace': ''}],
        ))
    if on('use_lidar'):
        nodes.append(Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            emulate_tty=True,
            parameters=[arg('lidar_params') or _share('ydlidar_ros2_driver', 'params', 'X4-Pro.yaml'),
                        {'port': arg('lidar_port')}],
        ))
    if on('use_drive'):
        # 로봇 /cmd_vel은 TwistStamped다 (day1/motor/README.md).
        nodes.append(Node(
            package='robot_navigation',
            executable='drive_node',
            name='drive_node',
            output='screen',
            emulate_tty=True,
            parameters=[arg('drive_params') or _share('robot_navigation', 'config', 'drive.yaml'),
                        {'use_stamped': True}],
            remappings=[('cmd_vel_nav', 'cmd_vel')],
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_motor', default_value='true'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_drive', default_value='true'),
        DeclareLaunchArgument('motor_port', default_value='/dev/ttyACM0',
                              description='OpenCR 포트'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0',
                              description='라이다 포트'),
        DeclareLaunchArgument('tb3_params', default_value='',
                              description='비우면 turtlebot3_bringup/param/burger.yaml'),
        DeclareLaunchArgument('lidar_params', default_value='',
                              description='비우면 ydlidar_ros2_driver/params/X4-Pro.yaml'),
        DeclareLaunchArgument('drive_params', default_value='',
                              description='비우면 robot_navigation/config/drive.yaml'),
        OpaqueFunction(function=_nodes),
    ])
