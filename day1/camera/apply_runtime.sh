#!/usr/bin/env bash
# 노드 기동 후 실행. 재시작마다 재적용 필요.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
node="${1:-/camera/camera}"
ros2 param set "$node" depth_module.emitter_enabled 0
ros2 param set "$node" rgb_camera.enable_auto_white_balance false
ros2 param set "$node" rgb_camera.enable_auto_exposure false
ros2 param get "$node" depth_module.emitter_enabled
ros2 param get "$node" rgb_camera.enable_auto_white_balance
ros2 param get "$node" rgb_camera.enable_auto_exposure
