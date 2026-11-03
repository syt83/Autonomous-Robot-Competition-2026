"""카메라 드라이버 + cube_node를 한 번에 실행 (Pi에서 실행).

  realsense2_camera  D435i 컬러만 640x480 30 fps (깊이·적외선·IMU 끔)
  cube_node          /perception/cube 발행. 시작하면 드라이버의 프로젝터를 끄고 노출 설정을 넣는다.

사용:
  ros2 launch cube_perception cube.launch.py
  ros2 launch cube_perception cube.launch.py use_camera:=false   # 드라이버를 따로 띄웠을 때
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rs_launch = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        condition=IfCondition(LaunchConfiguration('use_camera')),
        launch_arguments={
            'camera_namespace': 'camera', 'camera_name': 'camera',
            'enable_color': 'true', 'enable_depth': 'false',
            'enable_infra1': 'false', 'enable_infra2': 'false',
            'enable_gyro': 'false', 'enable_accel': 'false',
            'rgb_camera.color_profile': '640x480x30',
        }.items(),
    )
    node = Node(
        package='cube_perception',
        executable='cube_node',
        name='cube_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            'auto_exposure': LaunchConfiguration('auto_exposure'),
            'auto_white_balance': LaunchConfiguration('auto_white_balance'),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('auto_exposure', default_value='true',
                              description='데이터셋은 자동 노출로 찍었다. 경기장 조명에서 고정값을 정하면 바꾼다'),
        DeclareLaunchArgument('auto_white_balance', default_value='true'),
        camera,
        node,
    ])
