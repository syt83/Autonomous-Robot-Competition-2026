#!/usr/bin/env bash
# 파이프라인 패키지를 Pi의 ~/nav_ws/src로 복사하고 빌드한다. 노트북에서 실행한다.
#   cube_perception   (tests/camera: 카메라, 큐브 접근, 그리퍼)
#   robot_interfaces  (tests/interfaces/robot_interfaces: /perception/cube 메시지)
#   robot_navigation  (tests/Lidar/robot_navigation: LiDAR 주행, B 파트)
#   mission1          (tests/mission1: 임무 1 격자 주행. 시뮬레이션은 보내지 않는다)
#   mission2          (tests/mission2: 임무 2 경기 노드·판단 로직·설정. 시뮬레이션·테스트는 보내지 않는다)
# 사용: ./deploy_to_pi.sh <Pi 사용자>@<Pi IP>   예: ./deploy_to_pi.sh pi@10.226.155.248
# 비밀번호는 ssh가 물어본다.
set -e
TARGET="${1:?사용: $0 <사용자>@<Pi IP>}"
CAMERA_DIR="$(cd "$(dirname "$0")/.." && pwd)"                   # tests/camera
TESTS_DIR="$(dirname "$CAMERA_DIR")"                             # tests
IFACE_DIR="$TESTS_DIR/interfaces/robot_interfaces"
NAV_DIR="$TESTS_DIR/Lidar/robot_navigation"
MISSION1_DIR="$TESTS_DIR/mission1"

ssh "$TARGET" 'mkdir -p ~/nav_ws/src && cd ~/nav_ws/src && rm -rf cube_perception robot_interfaces robot_navigation mission1 mission2'
# tools(노트북 전용)와 캐시는 보내지 않는다.
tar czf - -C "$CAMERA_DIR" --exclude=__pycache__ --exclude=.pytest_cache --exclude=tools . \
  | ssh "$TARGET" 'mkdir -p ~/nav_ws/src/cube_perception && tar xzf - -C ~/nav_ws/src/cube_perception'
tar czf - -C "$(dirname "$IFACE_DIR")" robot_interfaces | ssh "$TARGET" 'tar xzf - -C ~/nav_ws/src'
tar czf - -C "$(dirname "$NAV_DIR")" --exclude=__pycache__ --exclude=.pytest_cache robot_navigation \
  | ssh "$TARGET" 'tar xzf - -C ~/nav_ws/src'
tar czf - -C "$TESTS_DIR" --exclude=__pycache__ --exclude=.pytest_cache --exclude=mission1/sim mission1 \
  | ssh "$TARGET" 'tar xzf - -C ~/nav_ws/src'
tar czf - -C "$TESTS_DIR" --exclude=__pycache__ --exclude=.pytest_cache --exclude=mission2/test mission2 \
  | ssh "$TARGET" 'tar xzf - -C ~/nav_ws/src'

ssh "$TARGET" 'source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && cd ~/nav_ws \
  && colcon build --symlink-install --packages-select robot_interfaces mission1 robot_navigation cube_perception mission2'
echo "완료: Pi에서 ~/nav_ws/src/cube_perception/scripts/pi_mission_test.sh 로 전체를 실행한다."
