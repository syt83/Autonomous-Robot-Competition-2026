#!/usr/bin/env bash
# 정지 신호: drive_node를 끄고 0 속도 명령을 낸다.
# 노트북에서 실행한다. 사용: ./stop.sh
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: false}"
