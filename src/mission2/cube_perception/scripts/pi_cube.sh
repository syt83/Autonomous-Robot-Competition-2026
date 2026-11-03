#!/usr/bin/env bash
# Pi에서 카메라 드라이버 + cube_node를 실행한다. Pi에서 실행한다.
# 사용: ~/mission2_ws/src/cube_perception/scripts/pi_cube.sh [launch 인자...]
# 확인: 다른 Pi 터미널에서 ros2 topic echo /perception/cube
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
source ~/mission2_ws/install/setup.bash
exec ros2 launch cube_perception cube.launch.py "$@"
