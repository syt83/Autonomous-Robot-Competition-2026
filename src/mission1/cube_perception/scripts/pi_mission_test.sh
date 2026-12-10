#!/usr/bin/env bash
# Pi에서 전체 파이프라인(모터 + 라이다 + 주행 노드 + 카메라 + 큐브 접근 + 그리퍼 + twist_mux)을 한 번에 실행한다.
# 사용: ~/nav_ws/src/cube_perception/scripts/pi_mission_test.sh [launch 인자...]
# 두 노드 모두 시작 신호(mission_start.sh) 전까지 움직이지 않는다.
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # ROS 통신은 Pi 안에서만. 기본(SUBNET)이면 Wi-Fi가 다시 붙을 때 센서 데이터가 6~9초 끊겼다 (2026-11-12 시험)
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash      # ydlidar_ros2_driver
source ~/nav_ws/install/setup.bash       # robot_navigation, cube_perception, robot_interfaces (deploy_to_pi.sh로 빌드)
exec ros2 launch cube_perception mission_test.launch.py "$@"
