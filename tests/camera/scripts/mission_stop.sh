#!/usr/bin/env bash
# 큐브 접근 노드와 주행 노드를 멈춘다.
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
ros2 service call /approach_node/enable std_srvs/srv/SetBool "{data: false}"
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: false}"
