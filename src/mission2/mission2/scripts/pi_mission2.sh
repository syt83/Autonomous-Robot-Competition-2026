#!/usr/bin/env bash
# Pi에서 임무 2 전체(모터 + 라이다 + 카메라·큐브 인식 + 그리퍼 + mission2_node + twist_mux + 출발 대기 + 경기 기록)를 띄운다.
# 보통은 노트북의 mission2.sh ready가 이 스크립트를 시스템 서비스로 띄운다. 직접 띄울 때:
#   ~/mission2_ws/src/mission2/scripts/pi_mission2.sh [launch 인자...]   예: gripper_hardware:=false record:=false
# go 신호(~/.mission2/go) 전까지 로봇은 움직이지 않는다.
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # ROS 통신은 Pi 안에서만. 기본(SUBNET)이면 Wi-Fi가 다시 붙을 때 센서 데이터가 6~9초 끊겼다 (2026-11-12 시험)
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash       # ydlidar_ros2_driver
source ~/mission2_ws/install/setup.bash   # mission2, cube_perception, robot_navigation, robot_interfaces (deploy_to_pi.sh로 빌드)
# ~/nav_ws(임무 1)는 같이 불러오지 않는다. 패키지 이름이 같아 섞인다
exec ros2 launch mission2 mission2.launch.py "$@"
