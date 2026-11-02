# cube_perception (A. 인지)

빨간 큐브를 찾아 `/perception/cube`(`robot_interfaces/msg/Cube`)로 발행하는 ROS 2 패키지입니다. 경기에서는 **Pi 안에서만** 돕니다. 대회 규정상 시작 후 외부 통신이 금지되므로 노트북은 경기 중에 쓰지 않습니다.

```
D435i ─▶ realsense2_camera ─▶ /camera/camera/color/image_raw ─▶ cube_node ─▶ /perception/cube ─▶ 주행 노드(B)
```

**아직 `tests/`에 둡니다.** Pi와 로봇에서 확인이 끝나면 `src/`로 옮깁니다. 이 폴더 자체가 colcon 패키지(`package.xml`, `setup.py`)입니다.

## 폴더 구성

| 경로 | 내용 | Pi로 보내나 |
|---|---|---|
| `cube_detector/` | ROS에 의존하지 않는 검출 코어 (HSV 검출, 거리 계산, 검증 게이트, 시간 필터, 노란 경계 점 투영) | 보냄 |
| `cube_perception/cube_node.py` | ROS 2 노드: `/perception/cube`, 보이는 동안 `/perception/boundary` 발행 | 보냄 |
| `cube_perception/approach.py`, `approach_node.py` | 큐브 접근 경로 생성 (ROS 없는 규칙 + ROS 노드) | 보냄 |
| `cube_perception/mission2_node.py` | Mission 2 코어를 기존 큐브 토픽·그리퍼 서비스·LiDAR와 연결. 경계 추정 stale 시 정지 | 보냄 |
| `cube_perception/gripper_node.py`, `sts_servo.py` | 그리퍼 서보(Feetech STS3215, SO-ARM 팔로워 집게와 같은 구성) 열기·닫기 서비스와 드라이버 | 보냄 |
| `config/` | `hsv.yaml`(검출), `camera.yaml`(카메라·장착), `gate.yaml`(게이트·필터). 현장 조정값은 여기에만 둔다 | 보냄 |
| `launch/cube.launch.py` | 카메라 드라이버 + `cube_node` | 보냄 |
| `launch/mission_test.launch.py` | **전체 파이프라인**: 모터·라이다·주행 노드(B) + 카메라 + 큐브 접근 + 그리퍼 + twist_mux | 보냄 |
| `launch/mission2_test.launch.py` | Mission 2 파이프라인: 모터·라이다 + 같은 카메라·큐브 인식 + Mission 2 상태 제어 + 그리퍼 + twist_mux (`drive_node` 미실행) | 보냄 |
| `scripts/` | `deploy_to_pi.sh`(노트북 → Pi 복사·빌드, 주행 패키지 포함), `pi_setup.sh`(Pi 최초 설정), `pi_mission_test.sh`(전체 실행), `mission_start.sh`·`mission_stop.sh`, `pi_cube.sh`(카메라만) | 보냄 |
| `test/` | 단위 테스트 (`python3 -m pytest tests/camera -q`) | 보냄 |
| `tools/` | 노트북 전용 도구 (촬영, 평가, 캘리브레이션, 실시간 확인) | 보내지 않음 |

메시지 정의는 [`tests/interfaces/robot_interfaces`](../interfaces/robot_interfaces)에 있습니다. 근거와 측정 결과는 [데이터셋 문서](../../docs/guides/camera/dataset-and-results.md)에 있습니다.

## Pi에 올리고 실행하기

1. D435i를 Pi의 **파란색 USB 3 포트**에 꽂습니다.
2. 노트북에서 (Pi와 같은 네트워크):
   ```bash
   tests/camera/scripts/deploy_to_pi.sh pi@<Pi IP>
   ```
3. Pi에서:
   ```bash
   ~/nav_ws/src/cube_perception/scripts/pi_cube.sh
   ```
4. 확인 (Pi의 다른 터미널):
   ```bash
   export ROS_DOMAIN_ID=30 && source /opt/ros/jazzy/setup.bash && source ~/nav_ws/install/setup.bash
   ros2 topic echo /perception/cube
   ```

`cube_node`는 5초마다 `fps, 처리 ms, 캡처~발행 ms`를 로그로 남깁니다. `ROS_DOMAIN_ID`는 주행 노드와 같은 30을 씁니다.

## cube_node가 하는 일

- 카메라 프레임마다 한 번 발행합니다. 큐브가 없어도 `state=NONE`으로 발행하므로, 발행이 끊기면 카메라나 노드가 멈춘 것입니다.
- `header.stamp`는 카메라 캡처 시각입니다. 좌표는 `base_link` 기준 X 전방, Y 좌측(m)이고 방위각은 왼쪽이 +입니다.
- 시작하면 카메라 드라이버의 적외선 프로젝터를 끄고 자동 노출·화이트밸런스 설정을 넣습니다. 드라이버 launch의 `config_file`로는 이 값이 적용되지 않아서입니다.

## 노트북에서 시험하기

```bash
mkdir -p ~/cube_ws/src && ln -s ~/robot_ws/tests/camera ~/cube_ws/src/cube_perception \
  && ln -s ~/robot_ws/tests/interfaces/robot_interfaces ~/cube_ws/src/robot_interfaces
cd ~/cube_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
source install/setup.bash && ros2 launch cube_perception cube.launch.py
```

## 전체 파이프라인 시험 (주행 + 카메라 + 그리퍼)

```
/scan, /odom ─▶ drive_node (B, 벽 따라가기) ─▶ cmd_vel_nav ──────────┐
카메라 ─▶ cube_node ─▶ /perception/cube ─┐                             ├─▶ twist_mux ─▶ /cmd_vel
                    /scan, /odom ───────┴▶ approach_node ─▶ cmd_vel_approach ┘  approach(50) > navigation(10)
                                            │ 열기·닫기
                                            ▼
                                       gripper_node (STS3215, /dev/ttyACM*)
```

| 단계 | 동작 |
|---|---|
| 출발 | `approach_node`가 그리퍼를 열고, 주행 노드가 오른쪽 벽을 따라 탐색을 시작한다 |
| SEARCH | `approach_node`는 아무것도 내보내지 않는다. 주행 노드가 움직인다 |
| ALIGN | 큐브가 1.2 m 안에 확정되면 제어를 넘겨받아 제자리에서 방향을 맞춘다 |
| APPROACH | 큐브를 지나는 원호로 간다. 0.6 m 안에서는 0.08 m/s |
| CREEP | 큐브가 0.25 m 안으로 들어오면(카메라 아래로 빠지기 시작) 오도메트리로 0.20 m 곧게 서행 |
| CAPTURED | 정지한 채 그리퍼를 닫는다. 큐브가 끼어 덜 닫히고 멈추면 잡은 것으로 보고 `/drive_node/return_home`을 부른 뒤 제어를 돌려준다. 끝까지 닫히면(빈손) 다시 열고 큐브를 다시 찾는다 |
| 복귀 | 주행 노드가 왼쪽 벽을 따라 출발 위치로 돌아와 멈춘다 |

- 큐브 위치는 확정될 때마다 오도메트리 좌표로 저장한다. 카메라가 잠깐 놓치거나 가까이서 화면 밖으로 나가도 계속 간다.
- LiDAR는 큐브(50 mm)를 보지 못하므로, 큐브까지 가는 길에 LiDAR 점이 있으면 벽·장애물로 보고 접근을 그만둔다. 3초 동안 주행 노드에 맡긴 뒤 다시 시도한다.
- **ToF와 마이크로스위치가 아직 없다.** 지금은 서행 거리(`creep_distance_m`)만큼 가면 닫고, 서보가 멈춘 위치로 잡았는지 판단한다(`grasp_margin`).
- 주행 노드(B) 파일은 고치지 않았다. B가 열어 둔 `~/return_home` 서비스를 쓴다.

### Pi에서 실행

처음 한 번 (Pi에서, sudo 필요): pyserial·twist_mux 설치, 시리얼 장치 권한.

```bash
~/nav_ws/src/cube_perception/scripts/pi_setup.sh
```

노트북에서 올리기 (주행 패키지까지 같이 빌드):

```bash
tests/camera/scripts/deploy_to_pi.sh pi@<Pi IP>
```

Pi에서 실행과 출발·정지:

```bash
~/nav_ws/src/cube_perception/scripts/pi_mission_test.sh
```

```bash
~/nav_ws/src/cube_perception/scripts/mission_start.sh
```

```bash
~/nav_ws/src/cube_perception/scripts/mission_stop.sh
```

| launch 인자 | 기본 | 설명 |
|---|---|---|
| `use_gripper` | true | false면 그리퍼 없이 (큐브 앞에서 정지 후 바로 복귀) |
| `gripper_hardware` | true | false면 서보를 움직이지 않고 로그만 |
| `motor_port` | OpenCR by-id 경로 | `ttyACM0`/`ttyACM1` 번호는 꽂는 순서에 따라 바뀐다 |
| `lidar_port` | `/dev/ttyUSB0` | |

그리퍼 위치는 처음에 직접 재야 한다 (`config/gripper.yaml`의 `open_position`, `close_position`이 0이면 그리퍼를 움직이지 않는다).

```bash
python3 ~/nav_ws/src/cube_perception/scripts/gripper_sts.py watch     # 토크 끄고 손으로 열고 닫으며 위치 보기
python3 ~/nav_ws/src/cube_perception/scripts/gripper_sts.py close     # 위치를 넣은 뒤 닫기 (잡음/빈손 판정)
```

설정은 `config/approach.yaml`, `config/gripper.yaml`, `config/twist_mux.yaml`이다. LiDAR 각도 값(`scan_yaw_deg` 등)은 주행 노드의 `drive.yaml`과 같아야 한다.

처음 시험할 때는 로봇을 손으로 잡을 수 있게 두고, 그리퍼는 `gripper_hardware:=false`로 흐름만 먼저 본다.

## 임무 2 통합 시험 (초기 구현, 실기 미검증)

임무 2는 임무 1의 `drive_node`를 실행하지 않는다. 같은 `/perception/cube` 검출 결과와 `/gripper_node/open`, `/gripper_node/close` 서비스를 쓰고, 정확한 접근·정렬·CREEP·CAPTURE에는 임무 1의 `Approach` 상태 머신을 낮은 별도 속도 설정으로 재사용한다. 네 로봇의 몸체는 LiDAR 장애물로 처리하며, 주변이 가까우면 제자리 탐색 회전을 하지 않는다. 빈손이면 그리퍼를 열고 제한 횟수만큼 재접근한다. 파지 확인 뒤에는 복귀 서비스 대신 `DEFEND` 상태로 전환한다.

```bash
ros2 launch cube_perception mission2_test.launch.py gripper_hardware:=false
ros2 service call /mission2_node/enable std_srvs/srv/SetBool "{data: true}"
```

`/perception/boundary`는 노란 선에서 계산한 가장 가까운 바닥 점(`PointStamped`, `base_link`, 바퀴 축 기준, x=전방/y=좌측)을 뜻한다. 곧은 선이 화면 밖으로 이어지면 직선으로 연장한 점이다. 눈으로 확인하고 사진을 찍을 때는 `tools/view_boundary.py`를 쓴다. 카메라가 노란 선을 감지하지 못하거나 메시지가 stale이면 전략 노드는 정지한다. 현재 검출은 색상·연결 성분 기반의 초기판으로 조명, 선의 가림·화면 이탈, 점 좌표 오차를 실기 검증하지 않았다. 상대 로봇의 위치·큐브 보유 상태를 분류하는 추적기는 아직 연결하지 않았으며, 소유권 관련 코어 입력은 향후 검증된 추적기를 연결하기 위한 인터페이스다. 따라서 실제 노드는 현재 상대를 식별하지 않고 LiDAR 장애물로만 회피한다. **바퀴를 띄운 정지 검증 및 경기장 모형 시험 전에는 실제 모터를 켜지 않는다.** 그리퍼가 성공한 후의 물리적 큐브 유실 여부도 현재 확인하지 못한다.
