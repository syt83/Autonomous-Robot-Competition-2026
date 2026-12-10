# 임무 1 전체 코드

임무 1(큐브를 찾아 잡고 출발 칸으로 돌아오기)을 실물과 시뮬레이션에서 돌리는 데 필요한 코드를 한 폴더에 모았습니다. 이 폴더만 있으면 Pi에 배포하고, 실물을 실행하고, 시뮬레이션을 돌릴 수 있습니다.

## 구성

| 폴더 (ROS 패키지) | 내용 | 원본 |
|---|---|---|
| [mission1/](mission1/) | 격자 주행(`grid_nav.py`), 설정, 실물 실행 스크립트(`mission1.sh`), 2D·Gazebo 시뮬레이션 | `tests/mission1` |
| [cube_perception/](cube_perception/) | 카메라 큐브 인식, 큐브 접근, 그리퍼, 전체 실행 launch, 출발·정지 스크립트, HSV 보정 도구 | `tests/camera` |
| [robot_navigation/](robot_navigation/) | 주행 노드(`drive_node`), 녹화 노드, 모터·라이다 launch, 2D 시뮬레이터 기반(`test/sim.py`) | `tests/Lidar/robot_navigation` (B 파트) |
| [robot_interfaces/](robot_interfaces/) | `/perception/cube` 메시지 | `tests/interfaces/robot_interfaces` |
| [deploy_to_pi.sh](deploy_to_pi.sh) | 위 4개 패키지를 Pi `~/nav_ws`로 보내고 빌드 | 새로 만듦 |

실물에서 도는 노드와 패키지의 관계입니다.

```
mission1.sh ready → pi_mission_test.sh → cube_perception/launch/mission_test.launch.py
  ├─ robot_navigation: robot.launch.py (모터 turtlebot3_ros, 라이다 ydlidar)
  ├─ robot_navigation: drive_node (planner: grid_nav → mission1/grid_nav.py)   → cmd_vel_nav
  ├─ cube_perception:  cube.launch.py (RealSense + cube_node)                  → /perception/cube
  ├─ cube_perception:  approach_node                                            → cmd_vel_approach
  ├─ cube_perception:  gripper_node
  ├─ twist_mux (approach 50 > navigation 10)                                    → /cmd_vel
  └─ robot_navigation: mission_recorder (~/bags 녹화)
mission1.sh go → cube_perception/scripts/mission_go.py on (drive_node, approach_node 출발)
```

Pi에 따로 설치되어 있어야 하는 것: ROS 2 Jazzy, `turtlebot3_node`(burger 설정), `ydlidar_ros2_driver`(`~/ros2_ws`), `realsense2_camera`, `twist_mux`. 설치 절차는 [Pi SD 카드 새로 굽기](../../docs/guides/pi-sd-card-setup.md)와 [Pi RealSense 설치](../../docs/guides/camera/pi-realsense-setup.md)를 보세요.

## 사용

명령은 저장소 루트(`~/robot_ws`)에서 실행합니다.

```bash
src/mission1/deploy_to_pi.sh pi@<Pi IP>                       # 코드를 바꿨을 때만. Pi의 기존 코드는 백업됨
src/mission1/mission1/scripts/mission1.sh ready pi@<Pi IP>    # 준비 (미니맵은 ready mini). 로봇은 움직이지 않음
src/mission1/mission1/scripts/mission1.sh check               # 출발 전 점검. 오래 기다렸거나 노트북을 덮었다 열었으면. 로봇은 움직이지 않음
src/mission1/mission1/scripts/mission1.sh go                  # 출발 신호. 이후 PC logout
src/mission1/mission1/scripts/mission1.sh stop                # 연습 때 정지
```

시뮬레이션, 단위 테스트, 알고리즘 설명, 대회 때 주의할 점은 [mission1/README.md](mission1/README.md)를 보세요.

## 이 폴더를 만든 기준 (2026-11-02)

- **main(`fc372b5`)의 코드에 아직 PR 전인 임무 1 수정을 더했습니다.** 마지막으로 Pi에 배포해 실물로 주행에 성공한 코드와 같은 구성입니다. 더한 수정은 `go`·`stop` 지연 단축(`mission_go.py`, `mission_start.sh`, `mission_stop.sh`, `mission1.sh`), 출발 칸 맞추기 허용 오차(`fit_far_tol`), README입니다.
- **임무 2 코드와 실험 코드는 넣지 않았습니다.** `mission2*` 파일, `robot_navigation/experiments`, 각 패키지의 `deploy_to_pi.sh`를 뺐습니다. `setup.py`의 임무 2 실행 파일 항목도 뺐습니다.
- **실물 확인 전인 변경은 넣지 않았습니다.** 이후 main에 들어간 노란 경계 인식 정확도 개선(#51)과 그리퍼 유지 상태 발행(`gripper_hold.py`, #53)은 임무 1 파이프라인으로 실물 주행을 해 보지 않아 제외했습니다. 실물로 확인한 뒤 이 폴더에 반영합니다.
- 코드는 경로만 바꿨습니다. 시뮬레이션·테스트가 `tests/` 대신 이 폴더의 패키지를 읽도록 경로 상수를 고치고, 문서의 경로를 바꿨습니다.

**`tests/`의 원본은 그대로 있습니다.** 두 곳의 코드가 따로 바뀌면 어긋나므로, 앞으로 임무 1 코드를 어느 쪽에서 고칠지 팀에서 정해야 합니다. 각 패키지의 README(`cube_perception/README.md`, `robot_navigation/README.md`, `robot_interfaces/README.md`)는 원본을 그대로 복사한 것이라 `tests/` 기준 설명과 임무 2 설명이 남아 있습니다.
