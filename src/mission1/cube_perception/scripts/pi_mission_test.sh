#!/usr/bin/env bash
# Pi에서 전체 파이프라인(모터 + 라이다 + 주행 노드 + 카메라 + 큐브 접근 + 그리퍼 + twist_mux)을 한 번에 실행한다.
# 사용: ~/nav_ws/src/cube_perception/scripts/pi_mission_test.sh [launch 인자...]
# 두 노드 모두 시작 신호(mission_start.sh) 전까지 움직이지 않는다.
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash      # ydlidar_ros2_driver
source ~/nav_ws/install/setup.bash       # robot_navigation, cube_perception, robot_interfaces (deploy_to_pi.sh로 빌드)
exec ros2 launch cube_perception mission_test.launch.py "$@"
