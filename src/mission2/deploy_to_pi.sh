#!/usr/bin/env bash
# 임무 2에 필요한 패키지 4개를 Pi의 ~/mission2_ws/src로 복사하고 빌드한다. 노트북에서 실행한다.
#   mission2          경기 노드, 판단 로직, 설정, launch (test는 보내지 않는다)
#   cube_perception   카메라 큐브 인식, 큐브 접근 규칙, 노란 경계, 그리퍼 (tools·test는 보내지 않는다)
#   robot_navigation  모터·라이다 launch, 녹화 노드
#   robot_interfaces  /perception/cube 메시지
# 사용: src/mission2/deploy_to_pi.sh pi@<Pi IP>
# 임무 1(~/nav_ws)과 패키지 이름이 같아서 워크스페이스를 따로 둔다. 임무 1은 건드리지 않는다.
# 보내기 전에 Pi의 ~/mission2_ws/src를 ~/mission2_ws_src_backup_<시각>으로 복사해 둔다.
set -e
TARGET="${1:?사용: $0 <사용자>@<Pi IP>}"
HERE="$(cd "$(dirname "$0")" && pwd)"
EXCLUDE=(--exclude=__pycache__ --exclude=.pytest_cache --exclude='*.egg-info')

stamp=$(date +%Y%m%d_%H%M%S)
ssh "$TARGET" "mkdir -p ~/mission2_ws/src && cp -a ~/mission2_ws/src ~/mission2_ws_src_backup_$stamp \
  && cd ~/mission2_ws/src && rm -rf cube_perception robot_interfaces robot_navigation mission2"
echo "Pi 백업: ~/mission2_ws_src_backup_$stamp"

tar czf - -C "$HERE" "${EXCLUDE[@]}" \
    --exclude=mission2/test --exclude=mission2/conftest.py \
    --exclude=cube_perception/tools --exclude=cube_perception/test --exclude=cube_perception/conftest.py \
    --exclude=robot_navigation/tools \
    mission2 cube_perception robot_navigation robot_interfaces \
  | ssh "$TARGET" 'tar xzf - -C ~/mission2_ws/src'

ssh "$TARGET" 'source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && cd ~/mission2_ws \
  && colcon build --symlink-install --packages-select robot_interfaces robot_navigation cube_perception mission2'
echo "완료: Pi에서 source ~/mission2_ws/install/setup.bash 후 ros2 launch mission2 mission2.launch.py"
echo "      (~/nav_ws/install/setup.bash를 같이 source하지 않는다. 임무 1 패키지와 섞인다)"
