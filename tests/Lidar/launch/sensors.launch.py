"""라이다 + 카메라 + 센서 장착 TF를 한 번에 실행.

TF: base_link -> laser_frame, base_link -> camera_link
장착 위치는 config/sensor_mounts.yaml에서 읽는다 (C가 마운트 확정 후 갱신).

사용:
  ros2 launch robot_bringup sensors.launch.py
  ros2 launch robot_bringup sensors.launch.py use_camera:=false   # 라이다만
"""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def static_tf(name, parent, child, x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        arguments=[
            '--x', str(x), '--y', str(y), '--z', str(z),
            '--roll', str(roll), '--pitch', str(pitch), '--yaw', str(yaw),
            '--frame-id', parent, '--child-frame-id', child,
        ],
    )


def generate_launch_description():
    share = get_package_share_directory('robot_bringup')
    launch_dir = os.path.join(share, 'launch')

    with open(os.path.join(share, 'config', 'sensor_mounts.yaml')) as f:
        mounts = yaml.safe_load(f)
    lidar = mounts['lidar']
    cam = mounts['camera']

    return LaunchDescription([
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'lidar.launch.py')),
            condition=IfCondition(LaunchConfiguration('use_lidar')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'camera.launch.py')),
            condition=IfCondition(LaunchConfiguration('use_camera')),
        ),

        static_tf('tf_base_to_laser', 'base_link', 'laser_frame',
                  x=lidar['x'], y=lidar['y'], z=lidar['z'],
                  yaw=math.radians(lidar['yaw_deg'])),
        # ROS 규약에서 +pitch는 x축(정면)이 아래를 향하는 방향이다.
        static_tf('tf_base_to_camera', 'base_link', 'camera_link',
                  x=cam['x'], y=cam['y'], z=cam['z'],
                  pitch=math.radians(cam['pitch_deg'])),
    ])
