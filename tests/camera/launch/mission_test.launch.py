"""전체 파이프라인 시험 launch: LiDAR 주행 + 카메라 큐브 접근 + 그리퍼 (Pi에서 실행).

  robot_navigation/robot.launch.py (use_drive:=false)  모터 /odom, 라이다 /scan
  drive_node        벽 따라가기 탐색·복귀        → cmd_vel_nav
  cube.launch.py    카메라 드라이버 + cube_node   → /perception/cube
  approach_node     큐브가 1.2 m 안에 확정되면 큐브까지 간다 → cmd_vel_approach
  gripper_node      출발할 때 열고, 큐브 앞에서 정지했을 때 닫는다 (Feetech STS3215, USB 어댑터)
  twist_mux         approach(50) > navigation(10) → /cmd_vel
  mission_recorder  주행 시작(mission_start.sh)부터 정지(mission_stop.sh)까지 ~/bags/rec_<시각>에 녹화

B 파트 파일은 고치지 않는다. 주행 노드를 직접 띄우는 이유는 출력을 /cmd_vel 대신 cmd_vel_nav로 내보내
twist_mux에 넣기 위해서다. 같이 쓰는 방식이 정해지면 robot_bringup으로 옮긴다.

사용:
  ros2 launch cube_perception mission_test.launch.py
  ros2 launch cube_perception mission_test.launch.py use_gripper:=false        # 그리퍼 없이
  ros2 launch cube_perception mission_test.launch.py gripper_hardware:=false   # 서보 없이 로그만
  ros2 launch cube_perception mission_test.launch.py record:=false             # 녹화 없이
  ros2 launch cube_perception mission_test.launch.py planner:=grid_nav         # 격자 주행 (grid_nav.py)
  ros2 launch cube_perception mission_test.launch.py planner:=grid_nav grid_nav_override:=mini   # 미니맵 5 × 5칸
  출발: scripts/mission_start.sh   정지: scripts/mission_stop.sh
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


OPENCR_PORT = '/dev/serial/by-id/usb-ROBOTIS_OpenCR_Virtual_ComPort_in_FS_Mode_FFFFFFFEFFFF-if00'


def _share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def _drive(context):
    # planner를 비워 두면 drive.yaml 값(path)을 쓴다. grid_nav_override:=mini는 config/grid_nav_mini.yaml
    extra = {'use_stamped': True}
    planner = LaunchConfiguration('planner').perform(context)
    if planner:
        extra['planner'] = planner
    override = LaunchConfiguration('grid_nav_override').perform(context)
    if override:
        extra['grid_nav_override'] = (_share('robot_navigation', 'config', f'grid_nav_{override}.yaml')
                                      if '/' not in override and not override.endswith('.yaml') else override)
    return [Node(
        package='robot_navigation',
        executable='drive_node',
        name='drive_node',
        output='screen',
        emulate_tty=True,
        parameters=[_share('robot_navigation', 'config', 'drive.yaml'), extra],
    )]


def generate_launch_description():
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('robot_navigation', 'launch', 'robot.launch.py')),
        launch_arguments={
            'use_drive': 'false',
            'motor_port': LaunchConfiguration('motor_port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
        }.items(),
    )
    drive = OpaqueFunction(function=_drive)
    cube = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('cube_perception', 'launch', 'cube.launch.py')))
    approach = Node(
        package='cube_perception',
        executable='approach_node',
        name='approach_node',
        output='screen',
        emulate_tty=True,
        parameters=[_share('cube_perception', 'config', 'approach.yaml'),
                    {'use_gripper': LaunchConfiguration('use_gripper')}],
    )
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
    recorder = Node(
        package='robot_navigation',
        executable='mission_recorder',
        name='mission_recorder',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('record')),
    )
    return LaunchDescription([
        # ttyACM 번호는 꽂는 순서에 따라 바뀐다. 2026-10-27 Pi에서 ttyACM0은 다른 USB 시리얼 장치(1a86),
        # OpenCR은 ttyACM1이었다. 번호 대신 by-id 경로를 쓴다.
        DeclareLaunchArgument('motor_port', default_value=OPENCR_PORT),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_gripper', default_value='true'),
        DeclareLaunchArgument('gripper_hardware', default_value='true',
                              description='false면 서보 없이 로그만 남긴다'),
        DeclareLaunchArgument('planner', default_value='',
                              description='drive_node 주행 방식. 비우면 drive.yaml 값(path). grid_nav: 격자 주행'),
        DeclareLaunchArgument('grid_nav_override', default_value='',
                              description='grid_nav 덮어쓰기 yaml. mini면 config/grid_nav_mini.yaml'),
        DeclareLaunchArgument('record', default_value='true',
                              description='주행 중 ~/bags에 rosbag 녹화'),
        robot, drive, cube, approach, gripper, mux, recorder,
    ])
