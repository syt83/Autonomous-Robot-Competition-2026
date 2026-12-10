#!/usr/bin/env bash
# Pi에서 카메라 드라이버 + cube_node를 실행한다. Pi에서 실행한다.
# 사용: ~/nav_ws/src/cube_perception/scripts/pi_cube.sh [launch 인자...]
# 확인: 다른 Pi 터미널에서 ros2 topic echo /perception/cube
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # ROS 통신은 Pi 안에서만. 기본(SUBNET)이면 Wi-Fi가 다시 붙을 때 센서 데이터가 6~9초 끊겼다 (2026-11-12 시험)
source /opt/ros/jazzy/setup.bash
source ~/nav_ws/install/setup.bash
exec ros2 launch cube_perception cube.launch.py "$@"
