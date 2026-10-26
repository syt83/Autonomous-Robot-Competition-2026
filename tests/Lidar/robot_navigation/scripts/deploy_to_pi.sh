#!/usr/bin/env bash
# robot_navigation 패키지를 Pi의 ~/nav_ws/src로 복사하고 빌드한다.
# 노트북에서 실행한다. 사용: ./deploy_to_pi.sh <Pi 사용자>@<Pi IP>   예: ./deploy_to_pi.sh pi@10.129.100.248
# ~/robot_ws(git 저장소)와 섞이지 않도록 별도 워크스페이스 ~/nav_ws를 쓴다.
# 비밀번호는 ssh가 물어본다. 스크립트에 적지 않는다.
set -e
TARGET="${1:?사용: $0 <사용자>@<Pi IP>}"
PKG_DIR="$(cd "$(dirname "$0")/.." && pwd)"

tar czf - -C "$(dirname "$PKG_DIR")" --exclude=__pycache__ --exclude=.pytest_cache "$(basename "$PKG_DIR")" \
  | ssh "$TARGET" 'mkdir -p ~/nav_ws/src && cd ~/nav_ws/src && rm -rf robot_navigation && tar xzf -'

ssh "$TARGET" 'source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash \
  && cd ~/nav_ws && colcon build --symlink-install --packages-select robot_navigation'
echo "완료: Pi에서 ./scripts/pi_bringup.sh 또는 아래 명령으로 실행한다."
echo "  source ~/ros2_ws/install/setup.bash && source ~/nav_ws/install/setup.bash && ros2 launch robot_navigation robot.launch.py"
