"""Mission 2 integration launch: shared cube camera + gripper + dedicated strategy node.

Also starts mission2_starter (go signal through a FIFO, scripts/README.md) and, unless
record:=false, a rosbag recording from launch until shutdown (~/bags/mission2).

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

# 경기 기록 토픽. 카메라 영상은 크기가 커서 넣지 않고 인지 결과만 남긴다
RECORD_TOPICS = [
    '/scan', '/odom', '/cmd_vel', '/cmd_vel_approach',
    '/perception/cube', '/perception/boundary',
    '/mission2_node/status', '/mission2_node/opponents', '/mission2_node/enabled', '/mission2_node/ready',
    '/gripper_node/state', '/gripper_node/feedback',
    '/rosout', '/tf', '/tf_static',
]


OPENCR_PORT = '/dev/serial/by-id/usb-ROBOTIS_OpenCR_Virtual_ComPort_in_FS_Mode_FFFFFFFEFFFF-if00'


def _share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def generate_launch_description():
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('robot_navigation', 'launch', 'robot.launch.py')),
        launch_arguments={
            'motor_port': LaunchConfiguration('motor_port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
        }.items(),
    )
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share('cube_perception', 'launch', 'cube.launch.py')))
    mission2 = Node(
        package='mission2',
        executable='mission2_node',
        name='mission2_node',
        output='screen',
        emulate_tty=True,
        parameters=[_share('mission2', 'config', 'mission2.yaml')],
    )
    gripper = Node(
        package='cube_perception',
        executable='gripper_node',
        name='gripper_node',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(LaunchConfiguration('use_gripper')),
        parameters=[_share('cube_perception', 'config', 'gripper.yaml'),
                    _share('mission2', 'config', 'gripper_mission2.yaml'),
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
    starter = Node(
        package='mission2',
        executable='mission2_starter',
        name='mission2_starter',
        output='screen',
        emulate_tty=True,
    )
    recorder = Node(
        package='robot_navigation',
        executable='mission_recorder',
        name='mission_recorder',
        output='screen',
        condition=IfCondition(LaunchConfiguration('record')),
        parameters=[{'bag_dir': '~/bags/mission2', 'topics': RECORD_TOPICS, 'record_on_start': True}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('motor_port', default_value=OPENCR_PORT),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_gripper', default_value='true'),
        DeclareLaunchArgument('gripper_hardware', default_value='true'),
        DeclareLaunchArgument('record', default_value='true', description='~/bags/mission2에 경기 기록'),
        robot, camera, mission2, gripper, mux, starter, recorder,
    ])
