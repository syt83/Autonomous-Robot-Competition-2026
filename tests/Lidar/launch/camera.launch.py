"""RealSense D435i 컬러 스트림 실행.

출력 토픽: /camera/color/image_raw, /camera/color/camera_info

사용:
  ros2 launch robot_bringup camera.launch.py

TODO(A): cube_detector를 C++ 컴포저블 노드로 옮기면, 이 파일을
ComposableNodeContainer(realsense2_camera::RealSenseNodeFactory + cube_detector)로 바꿔
같은 프로세스에서 이미지 복사 없이 넘긴다. (docs/architecture/README.md "지연 최소화")
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('robot_bringup'), 'config', 'realsense_color.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='RealSense 파라미터 파일'),
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='camera',
            namespace='',
            output='screen',
            emulate_tty=True,
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
