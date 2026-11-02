#!/usr/bin/env bash
# 출발 신호: drive_node를 켠다. 이때 로봇의 현재 위치를 "출발 위치"로 기억한다.
# 노트북에서 실행한다. 사용: ./start.sh
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: true}"
