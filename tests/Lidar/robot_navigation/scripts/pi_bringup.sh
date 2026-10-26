#!/usr/bin/env bash
# Pi에서 모터 + 라이다 + 주행 노드를 한 번에 실행한다 (robot.launch.py). Pi에서 실행한다.
# 사용: ~/nav_ws/src/robot_navigation/scripts/pi_bringup.sh [launch 인자...]
#   예: pi_bringup.sh lidar_port:=/dev/ttyUSB1 motor_port:=/dev/ttyACM1
# drive_node는 시작 신호(start.sh) 전까지 움직이지 않는다.
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash      # ydlidar_ros2_driver
source ~/nav_ws/install/setup.bash       # robot_navigation
exec ros2 launch robot_navigation robot.launch.py "$@"
