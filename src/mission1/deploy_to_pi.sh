#!/usr/bin/env bash
# 임무 1에 필요한 패키지 4개를 Pi의 ~/nav_ws/src로 복사하고 빌드한다. 노트북에서 실행한다.
#   mission1          격자 주행 (시뮬레이션·테스트·노트북용 scripts는 보내지 않는다)
#   cube_perception   카메라, 큐브 접근, 그리퍼, 실행 스크립트 (tools·test는 보내지 않는다)
#   robot_navigation  주행 노드, 녹화 노드, 모터·라이다 launch (B 파트)
#   robot_interfaces  /perception/cube 메시지
# 사용: src/mission1/deploy_to_pi.sh pi@<Pi IP>
# 보내기 전에 Pi의 ~/nav_ws/src를 ~/nav_ws_src_backup_<시각>으로 복사해 둔다.
set -e
TARGET="${1:?사용: $0 <사용자>@<Pi IP>}"
HERE="$(cd "$(dirname "$0")" && pwd)"
EXCLUDE=(--exclude=__pycache__ --exclude=.pytest_cache --exclude='*.egg-info')

stamp=$(date +%Y%m%d_%H%M%S)
ssh "$TARGET" "mkdir -p ~/nav_ws/src && cp -a ~/nav_ws/src ~/nav_ws_src_backup_$stamp \
  && cd ~/nav_ws/src && rm -rf cube_perception robot_interfaces robot_navigation mission1"
echo "Pi 백업: ~/nav_ws_src_backup_$stamp"

tar czf - -C "$HERE" "${EXCLUDE[@]}" \
    --exclude=mission1/sim --exclude=mission1/test --exclude=mission1/scripts \
    --exclude=cube_perception/tools --exclude=cube_perception/test --exclude=cube_perception/conftest.py \
    --exclude=robot_navigation/test --exclude=robot_navigation/tools \
    mission1 cube_perception robot_navigation robot_interfaces \
  | ssh "$TARGET" 'tar xzf - -C ~/nav_ws/src'

ssh "$TARGET" 'source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && cd ~/nav_ws \
  && colcon build --symlink-install --packages-select robot_interfaces mission1 robot_navigation cube_perception'
echo "완료: 노트북에서 src/mission1/mission1/scripts/mission1.sh ready 로 준비한다."
