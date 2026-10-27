#!/usr/bin/env bash
# 주행 노드와 큐브 접근 노드에 출발 신호를 보낸다. 로봇을 출발 위치에 놓고 실행한다.
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
ros2 service call /approach_node/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: true}"
