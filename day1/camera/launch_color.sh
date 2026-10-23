#!/usr/bin/env bash
# 2026-10-22 대화에서 재작성. Pi에서 수동 실행.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
exec ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=camera camera_name:=camera \
  enable_color:=true enable_depth:=false \
  enable_infra1:=false enable_infra2:=false \
  enable_gyro:=false enable_accel:=false \
  rgb_camera.color_profile:=640x480x30 \
  rgb_camera.enable_auto_exposure:=false
