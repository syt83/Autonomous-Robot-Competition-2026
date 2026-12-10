#!/usr/bin/env bash
# 큐브 접근 노드와 주행 노드를 멈춘다.
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # ROS 통신은 Pi 안에서만. 기본(SUBNET)이면 Wi-Fi가 다시 붙을 때 센서 데이터가 6~9초 끊겼다 (2026-11-12 시험)
source /opt/ros/jazzy/setup.bash
python3 "$(cd "$(dirname "$0")" && pwd)/mission_go.py" off
