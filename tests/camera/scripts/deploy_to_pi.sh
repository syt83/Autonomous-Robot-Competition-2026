#!/usr/bin/env bash
# cube_perception과 robot_interfaces를 Pi의 ~/nav_ws/src로 복사하고 빌드한다.
# 노트북에서 실행한다. 사용: ./deploy_to_pi.sh <Pi 사용자>@<Pi IP>   예: ./deploy_to_pi.sh pi@10.37.230.248
# robot_navigation(B)과 같은 워크스페이스 ~/nav_ws를 쓴다. 비밀번호는 ssh가 물어본다.
set -e
TARGET="${1:?사용: $0 <사용자>@<Pi IP>}"
CAMERA_DIR="$(cd "$(dirname "$0")/.." && pwd)"                   # tests/camera
IFACE_DIR="$(cd "$CAMERA_DIR/../interfaces/robot_interfaces" && pwd)"

ssh "$TARGET" 'mkdir -p ~/nav_ws/src && rm -rf ~/nav_ws/src/cube_perception ~/nav_ws/src/robot_interfaces'
# tools(노트북 전용)와 캐시는 보내지 않는다.
tar czf - -C "$CAMERA_DIR" --exclude=__pycache__ --exclude=.pytest_cache --exclude=tools . \
  | ssh "$TARGET" 'mkdir -p ~/nav_ws/src/cube_perception && tar xzf - -C ~/nav_ws/src/cube_perception'
tar czf - -C "$(dirname "$IFACE_DIR")" robot_interfaces | ssh "$TARGET" 'tar xzf - -C ~/nav_ws/src'

ssh "$TARGET" 'source /opt/ros/jazzy/setup.bash && cd ~/nav_ws \
  && colcon build --symlink-install --packages-select robot_interfaces cube_perception'
echo "완료: Pi에서 ~/nav_ws/src/cube_perception/scripts/pi_cube.sh 로 실행한다."
