# 임무 2 전체 코드

임무 2(중앙의 큐브를 확보하고 종료 시점까지 지키기)를 실물과 시뮬레이션에서 돌리는 데 필요한 코드를 한 폴더에 모았습니다. 이 폴더만 있으면 Pi에 배포하고 실행할 수 있습니다. FSM 설계는 [docs/architecture/mission2/fsm.md](../../docs/architecture/mission2/fsm.md)에 있고, 이 폴더에 구현합니다.

## 구성

| 폴더 (ROS 패키지) | 내용 | 원본 |
|---|---|---|
| [mission2/](mission2/) | 경기 노드 `mission2_node`, 판단 로직, LiDAR 경계·상대 추정, 설정, launch, 회피 시뮬레이션 | `tests/camera/cube_perception/mission2_node.py`, `tests/Lidar/robot_navigation/robot_navigation/mission2.py`와 그 설정·테스트를 한 패키지로 모으고, LiDAR 경계 추정·상대 회피를 더함 |
| [cube_perception/](cube_perception/) | 빨간 큐브 인식(`cube_node`), 큐브 접근 규칙(`approach.py`), 노란 경계, 그리퍼(`gripper_node`) | `src/mission1/cube_perception` + main의 노란 경계(#51)·그리퍼 상태(#53) |
| [robot_navigation/](robot_navigation/) | 모터·라이다 launch(`robot.launch.py`), 녹화 노드 | `src/mission1/robot_navigation`에서 임무 1 주행 코드를 뺌 |
| [robot_interfaces/](robot_interfaces/) | `/perception/cube` 메시지 | `src/mission1/robot_interfaces` 그대로 |
| [deploy_to_pi.sh](deploy_to_pi.sh) | 위 4개 패키지를 Pi `~/mission2_ws`로 보내고 빌드 | 새로 만듦 |

실물에서 도는 노드입니다.

```
mission2/launch/mission2.launch.py
  ├─ robot_navigation: robot.launch.py (모터 turtlebot3_ros, 라이다 ydlidar)        → /odom, /scan
  ├─ cube_perception:  cube.launch.py (RealSense + cube_node)                       → /perception/cube, /perception/boundary
  ├─ mission2:         mission2_node (cube_perception/approach.py를 불러 씀)         → cmd_vel_approach
  ├─ cube_perception:  gripper_node (gripper.yaml + mission2/config/gripper_mission2.yaml) → ~/state
  └─ twist_mux                                                                       → /cmd_vel
```

## 임무 1에서 가져온 것과 뺀 것

**그대로 가져옴** (임무 1 실물 주행에서 쓰던 코드와 같음)

| 기능 | 파일 |
|---|---|
| 빨간 큐브 검출 | `cube_perception/cube_detector/hsv_detector.py`, `gate.py`, `tracker.py`, `config/hsv.yaml`, `gate.yaml` |
| 카메라 거리 계산 | `cube_detector/geometry.py`(#51로 갱신), `config/camera.yaml` |
| 큐브 노드·카메라 launch | `cube_perception/cube_node.py`, `launch/cube.launch.py` |
| 큐브 접근 규칙 (정렬·서행·집기) | `cube_perception/approach.py`, `config/approach.yaml` (임무 2 값은 `mission2/config/mission2_approach.yaml`로 덮어씀) |
| 그리퍼 드라이버 | `cube_perception/sts_servo.py`(#53으로 갱신), `scripts/gripper_sts.py` |
| 속도 중재 | `config/twist_mux.yaml` |
| 모터·라이다 실행 | `robot_navigation/launch/robot.launch.py` (주행 노드 부분만 뺌) |
| 녹화 | `robot_navigation/mission_recorder.py`, `scripts/fetch_bags.sh`, `tools/analyze_bag.py` |
| 노트북 도구 | `cube_perception/tools/` (HSV 보정, 실시간 확인. `view_boundary.py` 추가) |

**main의 새 버전으로 바꿈** (임무 1 폴더에는 아직 없음, 임무 2에 필요)

- 노란 경계 거리·방향 계산 (#51): `yellow_boundary.py`, `geometry.py`, `config/boundary.yaml`, `test/test_yellow_boundary.py`
- 그리퍼 유지 상태 발행 (#53): `gripper_node.py`, `gripper_hold.py`, `sts_servo.py`, `config/gripper.yaml`, `test/test_gripper_hold.py`

**뺌** (임무 1 전용)

- `approach_node`(임무 1 접근 노드. 임무 2는 `mission2_node`가 `approach.py`를 직접 씀), `launch/mission_test.launch.py`
- 출발·정지·진행 표시 스크립트 `mission_go.py`, `mission_start.sh`, `mission_stop.sh`, `mission_watch.py`, `pi_mission_test.sh` (임무 1 노드 이름을 부름. 임무 2용은 따로 만든다)
- 임무 1 주행 `drive_node`와 그 부품(`gap_follower`, `homing`, `local_planner`, `map_return`, `mission`), `drive.yaml`, `drive.launch.py`, 관련 테스트·스크립트

**우선 규칙(SAFE_STOP·EDGE_ESCAPE·AVOID)에 쓸 임무 1 코드는 따로 없다.** 임무 1 `drive_node`의 안전장치는 스캔이 0.5초 끊기면 멈추는 것인데, `mission2/controller.py`가 이미 스캔·경계·오도메트리 끊김에 SAFE_STOP을 낸다. 탈락선과 상대 회피는 임무 1에 없는 기능이라 이 폴더의 `mission2/field.py`, `mission2/controller.py`를 쓴다.

## 사용

명령은 저장소 루트(`~/robot_ws`)에서 실행합니다.

```bash
src/mission2/deploy_to_pi.sh pi@<Pi IP>        # Pi의 ~/mission2_ws로 보내고 빌드. 기존 코드는 백업됨
```

```bash
# Pi에서
source ~/mission2_ws/install/setup.bash        # ~/nav_ws(임무 1)는 같이 source하지 않는다
ros2 launch mission2 mission2.launch.py
ros2 service call /mission2_node/enable std_srvs/srv/SetBool "{data: true}"
```

**임무 1과 워크스페이스를 나눴습니다.** 패키지 이름(`cube_perception` 등)이 같아서 한 워크스페이스에 두면 서로 덮어씁니다. 임무 1은 Pi의 `~/nav_ws`, 임무 2는 `~/mission2_ws`입니다.

노트북 시험 (빌드 없이):

```bash
cd src/mission2/mission2 && python3 -m pytest -q test
cd src/mission2/cube_perception && python3 -m pytest -q test
```

## 주의

- **`tests/`의 원본은 그대로 있습니다.** 두 곳이 따로 바뀌면 어긋나므로, 임무 2 코드는 앞으로 이 폴더에서 고칩니다.
- 각 패키지의 README(`cube_perception/README.md`, `robot_navigation/README.md`, `robot_interfaces/README.md`)는 원본을 복사한 것이라 `~/nav_ws` 경로와 임무 1 설명이 남아 있습니다.
- 임무 2 출발 신호 스크립트는 아직 없습니다. 지금은 위 `ros2 service call`로 켭니다. 경기에서는 임무 1처럼 출발 전 신호를 보내고 연결을 끊는 방식으로 만들어야 합니다(경기 중 통신 금지).
