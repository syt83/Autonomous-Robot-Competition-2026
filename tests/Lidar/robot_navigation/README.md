# robot_navigation

LiDAR만으로 벽과 장애물을 피해 주행하는 반응형 주행 노드입니다. 맵·SLAM·Nav2 없이 동작합니다. ([README](../../../README.md) B 담당: "SLAM은 쓰지 않는 구조")

기본 동작(`planner: wall`)은 **오른쪽 벽을 따라 60초 주행한 뒤, 180도 돌아 왼쪽 벽을 따라 출발 위치로 돌아와 멈추는 시험용 임무**입니다. 원래 복귀 조건은 "큐브를 잡으면"이고, 큐브 연동 전까지 시간으로 대신 시험합니다. 2026-10-26 실기에서 이 동작을 확인했습니다 ([시험](#시험) 참고).

**아직 실제 라이다·로봇에서 시험하지 않은 코드라 `tests/Lidar/`에 둡니다.** 확인이 끝나면 폴더째 `src/robot_navigation`으로 옮깁니다. 패키지 구조(`package.xml`, `setup.py`)는 그대로라 옮기기만 하면 됩니다.

```
/scan ─▶ drive_node ─▶ /cmd_vel_nav ─▶ twist_mux ─▶ /cmd_vel
```

## 빠른 시작: 다른 노트북에서 출발·정지만 하기

주행 노드는 Pi 안에서 돌고, 노트북은 출발·정지 신호만 보냅니다. 이 저장소나 패키지를 받을 필요가 없고, ROS 2 Jazzy만 설치되어 있으면 됩니다. 노트북과 Pi가 같은 와이파이에 있어야 합니다.

**0. Pi에서 먼저 실행되어 있어야 합니다** (Pi에 SSH 접속 후. 창을 닫아도 유지하려면 `tmux` 안에서 실행)

```bash
~/nav_ws/src/robot_navigation/scripts/pi_bringup.sh
```

**1. 터미널을 새로 열 때마다 (노트북)**

```bash
export ROS_DOMAIN_ID=30
source /opt/ros/jazzy/setup.bash
```

**2. 출발** (로봇을 돌아올 자리에 놓고 실행. 이 위치가 "출발 위치"가 됩니다)

```bash
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: true}"
```

**3. 정지**

```bash
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: false}"
```

- 출발하면 오른쪽 벽을 따라 60초 주행한 뒤 출발 위치로 돌아와 스스로 멈춥니다.
- 2번에서 `waiting for service to become available...`만 계속 나오면 `ROS_DOMAIN_ID`가 30이 아니거나 Pi의 launch가 꺼진 것입니다. `ros2 service list | grep drive_node`로 `/drive_node/enable`이 보이는지 확인합니다.
- 노트북에서 `drive_node`를 따로 띄우지 마세요. Pi와 동시에 명령을 내면 충돌합니다.
- 정지 신호는 와이파이가 끊기면 늦게 먹을 수 있습니다. 로봇 옆에서 전원을 직접 끌 수 있게 해 두세요.
- 위 2·3번은 이 저장소를 받았다면 `./scripts/start.sh`, `./scripts/stop.sh`로도 실행할 수 있습니다.

## 파일 구성

| 파일 | 내용 |
|---|---|
| `robot_navigation/wall_follower.py` | 벽 따라가기 (기본). 오른쪽·왼쪽 벽, 안쪽·바깥쪽 모서리 처리. ROS 의존 없음 |
| `robot_navigation/mission.py` | 시험 임무: 탐색 → 180도 회전 → 복귀 → 출발 위치 정지. ROS 의존 없음 |
| `robot_navigation/gap_follower.py` | 스캔 전처리(`prepare_scan`)와 gap 주행 계산. ROS 의존 없음 |
| `robot_navigation/local_planner.py` | grid 주행 (실험용, 기본값 아님) |
| `robot_navigation/drive_node.py` | ROS 2 노드. `/scan`·`/odom` 구독, `/cmd_vel_nav` 발행, 출발·정지·복귀 서비스, 스캔 끊김 정지 |
| `config/drive.yaml` | 현장 조정값 전부 (값마다 근거를 주석으로 적음) |
| `launch/robot.launch.py` | 모터 + 라이다 + 주행 노드를 한 번에 실행 |
| `launch/drive.launch.py` | 주행 노드만 실행 |
| `scripts/start.sh`, `scripts/stop.sh` | 출발·정지 신호 (`~/enable` 서비스 호출) |
| `scripts/deploy_to_pi.sh` | 패키지를 Pi `~/nav_ws`로 복사하고 빌드 |
| `scripts/pi_bringup.sh` | Pi에서 `robot.launch.py` 실행 |
| `test/` | 단위 시험 (`sim.py`는 2D 시뮬레이터) |

## 주행 방식 (`planner: wall`, 기본값)

오른쪽 벽을 `wall_dist`(0.20 m) 거리로 따라갑니다. 벽이 이어져 있으면 통로를 따라 계속 가므로, gap 방식처럼 방금 지나온 길로 되돌아가는 일이 적습니다.

| 상태 | 조건 | 동작 |
|---|---|---|
| FIND | 벽을 아직 못 만남 | 직진 |
| FOLLOW | 옆 벽이 보임 | 옆(90도)·앞옆(45도) 광선으로 벽 각도·거리를 구해 조향 (F1TENTH 방식) |
| INNER | 정면이 `turn_distance`(0.25 m) 안으로 막힘 | 벽 반대쪽으로 제자리 회전. 정면이 `turn_distance + turn_release`보다 트일 때까지 유지 |
| OUTER | 따라가던 벽이 끊김 (바깥 모서리) | 반지름 `wall_dist` 원을 그리며 벽 쪽으로 돌아 들어감 |

### 시험 임무 (`mission.py`)

| 단계 | 내용 |
|---|---|
| EXPLORE | 오른쪽 벽 따라가기, `explore_time`(60초) 동안 |
| TURN | 오도메트리 yaw로 제자리 180도 회전 |
| RETURN | 왼쪽 벽 따라가기. 나갈 때 오른쪽에 둔 벽을 왼쪽에 두므로 온 길을 거꾸로 되짚음 |
| APPROACH | 출발 위치가 0.8 m 안이고 그 방향이 트여 있으면 오도메트리로 직접 감. 막히면 3초간 벽 따라가기 후 재시도 |
| DONE | 출발 위치 10 cm 안에서 정지 |

- 출발 위치는 `~/enable` 호출 시점의 오도메트리 위치입니다. 오도메트리 오차는 APPROACH 진입·도착 판단에만 영향을 줍니다.
- `~/return_home`(Trigger)을 부르면 EXPLORE 중에 바로 복귀를 시작합니다. 큐브 확보 신호를 연결할 자리입니다 (TODO).
- `planner: wall`은 `/odom`이 들어오기 전에는 출발을 거부합니다.

## 동작 (Follow the Gap 변형, `planner: gap`)

1. **전처리**
   - 직전 스캔과 비교해, `near_confirm_range` 안에서 깜빡이는 유령 점을 지운다 (`confirm_near`).
   - `scan_yaw_deg`로 라이다 각도를 로봇 정면 기준으로 바꾼다.
   - 정면 ±`fov_deg` 안의 점만 쓰고, `self_filter_range`보다 가까운 점(몸체)은 무시한다.
   - `max_range`보다 먼 값은 잘라 낸다.
2. **긴 무효 구간 처리:** 무효값이 `max_invalid_deg` 이상 이어지면, 그 방향은 `stop_distance`에 장애물이 있다고 본다.
3. **방향별 여유 거리:** 각 방향에 대해 "로봇 폭(`bubble_radius`)으로 그 방향으로 가면 갈 수 있는 거리"를 구한다.
   - 장애물 점 d는 좌우 asin(`bubble_radius`/d) 범위의 방향을 d까지로 제한한다.
4. **목표 방향 선택:** 여유 거리가 `gap_threshold`보다 큰 방향 중 아래 점수가 가장 높은 곳을 고른다.
   - 점수 = 주변 ±`smooth_deg` 평균 여유 거리 − `front_weight`×|정면과 각도| − `prev_weight`×|직전 목표와 각도|
   - 직전 목표 항이 있어야 비슷한 빈 곳이 좌우에 있을 때 목표가 스캔마다 뒤집히지 않는다.
5. **회전 속도:** `k_angular` × 목표 각도 (`max_angular`로 제한).
6. **전진 속도:** 정면 ±`front_deg`의 최소 거리에 따라 줄인다.
   - `slow_distance` 이하: 선형 감속
   - `stop_distance` 미만, 또는 정면 유효점 비율이 `min_front_valid_ratio` 미만: 전진 0, 제자리 회전
   - 크게 꺾을수록 전진을 줄인다 (cos).
7. **갈 곳이 없을 때:** 제자리 회전한다. 한 번 정한 회전 방향은 뚫릴 때까지 유지한다.

### 지금까지 고친 문제 (2026-10-25 실기 시험)

| 증상 | 원인 | 수정 |
|---|---|---|
| 제자리에서 도리도리 | 막혔을 때 회전 방향을 스캔마다 새로 정함 | 막힌 동안 회전 방향 유지 (`prev_turn`) |
| 앞이 뚫렸는데 안 감 | 라이다가 뒤로 돌아가 장착됨 | `scan_yaw_deg: 180` |
| 벽이 있는데 돌진 | 라이다 무효값(0)을 빈 공간으로 봄 | 긴 무효 구간은 장애물, 정면이 안 보이면 전진 안 함 |
| 정면이 뚫렸는데 정지 | 정면 0.13~0.14 m 유령 점 | `confirm_near`, `self_filter_range` |
| 400 mm 통로 통과 불가 (시뮬레이션) | 팽창 반경 0.25 m가 너무 큼 | `bubble_radius: 0.12` |
| 제자리에서 좌우로 떨림 (녹화 72초에 107번 뒤집힘) | 장애물이 자기 방향까지 막아 시야 끝 부스러기만 남음 | 방향별 여유 거리 + 직전 목표 가산점 |
| 벽 앞에서 좌우로 떨림 (10/26) | 짧은 무효값 구간을 1.5 m로 봐서 벽에 가짜 구멍이 생김 | 양옆 유효값 중 가까운 값으로 채움 + 벽 가까이에서 좌우 고정 (`side_lock_deg`) |
| 직진하다 벽 쪽으로 가서 멈추고 돌아섬 (10/26) | 정면 거리를 ±20° 부채꼴로 재서 옆벽에 반응, 부채꼴 밖 앞 모서리 장애물은 놓침 | 로봇 폭(±`front_half_width`) 직사각형 안의 전방 거리로 변경 |
| 막다른 주머니 통로에 들어갔다 돌아 나옴 (시뮬레이션) | 직선 여유 거리만 봐서 꺾이는 옆길 출구를 못 찾음 | `planner: grid` 추가 (실험 중, 벽 앞 좌우 뒤집힘이 gap보다 많아 기본값은 gap) |
| 오른쪽 벽을 따라간다면서 왼쪽 벽으로 감, 출발 위치로 못 돌아옴 (10/26) | 라이다 스캔 각도가 시계 방향으로 늘어나는데 반시계로 가정해 좌우가 뒤집힘. 오도메트리로 스캔을 겹쳐 그리면 뒤집었을 때만 벽이 선명하게 겹침 (3 cm 칸 1,261개 vs 6,168개) | `scan_direction: -1.0` |
| 갔다가 되돌아오기 반복 (10/26, 94초에 22번 돌아섬) | "가장 트인 쪽" 선택은 방금 지나온 통로로 다시 감 | 벽 따라가기(`planner: wall`) |
| 벽에 부딪힘 (노트북 실행, 10/26) | (추정, Pi 실행에서는 재현되지 않음) 노트북-Pi 와이파이에서 스캔이 0.25초 이상 끊긴 것이 정지 상태에서도 120초에 22번(최대 1.4초), 주행 중 최대 4초. 끊기는 동안 마지막 명령(회전 1 rad/s, 전진 0.18 m/s)이 유지됨 | 주행 노드를 Pi에서 실행 (아래 "Pi에서 실행") |
| 가다 멈추고 3~8초 제자리 회전 반복 (10/26) | 갈 곳이 뒤에 있는데 정면 ±90°만 보고 회전 방향을 정함, 회전 0.6 rad/s | 직진하다 막히면 360°에서 가장 적게 도는 쪽으로 회전, `turn_in_place: 1.0`, 시야 밖 장애물도 팽창에 포함 |

## 안전 동작

- **출발 전 정지:** `start_enabled: false`가 기본입니다. 서비스로 출발시키기 전에는 아무 명령도 내지 않습니다. (규정: 시작 신호 전 대기)
- **스캔 끊김 정지:** `/scan`이 `scan_timeout`(0.5초) 동안 없으면 0 명령을 냅니다.
- **종료 시 정지:** Ctrl+C로 끄면 마지막으로 0 명령을 보냅니다.

## 실행

### Pi에서 실행 (권장)

주행 노드를 노트북에서 돌리면 와이파이 끊김 때문에 판단이 늦어 벽에 부딪혔습니다. **주행 노드는 Pi에서** 돌리고, 노트북에서는 출발·정지 신호만 보냅니다.

```bash
# 1. 처음 한 번, 코드를 고칠 때마다 (노트북). 비밀번호는 ssh가 물어본다.
./scripts/deploy_to_pi.sh pi@<Pi IP>

# 2. Pi에서 모터 + 라이다 + 주행 노드 실행
~/nav_ws/src/robot_navigation/scripts/pi_bringup.sh

# 3. 노트북에서 출발 / 정지 (ROS_DOMAIN_ID=30 기본값)
./scripts/start.sh      # 이 위치를 출발 위치로 기억하고 60초 탐색 → 복귀 → 정지
./scripts/stop.sh
```

- `ros2 node list`에 `turtlebot3_node`, `ydlidar_ros2_driver_node`, `drive_node`가 보여야 합니다.
- 노트북의 터미널은 `ROS_DOMAIN_ID`를 30으로 맞춰야 서비스가 보입니다 (`echo 'export ROS_DOMAIN_ID=30' >> ~/.bashrc`).
- 모터 노드가 "Failed connection"이면 OpenCR 리셋 버튼을 누르고 다시 실행합니다.
- Pi가 재부팅되면 launch도 같이 꺼집니다 (2026-10-26에 두 번 확인). 배터리·전원 케이블을 점검합니다.

### 한 번에 실행 (`robot.launch.py`, Pi)

모터(`turtlebot3_node`), 라이다(`ydlidar_ros2_driver`), 주행 노드를 한 번에 띄운다. TurtleBot3 공식 bringup은 LDS 라이다 기준이라 YDLIDAR를 켜 주지 않아서 따로 묶었다.

```bash
ros2 launch robot_navigation robot.launch.py                       # 셋 다
ros2 launch robot_navigation robot.launch.py use_drive:=false      # 주행 노드는 노트북에서 돌릴 때
ros2 launch robot_navigation robot.launch.py lidar_port:=/dev/ttyUSB1 motor_port:=/dev/ttyACM1

ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: true}"   # 출발
```

| 인자 | 기본값 |
|---|---|
| `use_motor` / `use_lidar` / `use_drive` | `true` |
| `motor_port` | `/dev/ttyACM0` |
| `lidar_port` | `/dev/ttyUSB0` |
| `tb3_params` | 비우면 `turtlebot3_bringup/param/burger.yaml` |
| `lidar_params` | 비우면 `ydlidar_ros2_driver/params/X4-Pro.yaml` |
| `drive_params` | 비우면 이 패키지의 `config/drive.yaml` |

`drive_node`는 `use_stamped: true`, `cmd_vel_nav → cmd_vel`로 실행된다 (twist_mux 없음).

### 노드별 실행

```bash
# 빌드 (Pi, ~/robot_ws). tests/ 아래에 있는 동안은 base-paths를 이 폴더로 지정한다.
colcon build --symlink-install --base-paths tests/Lidar/robot_navigation
source install/setup.bash

# 라이다 + 주행 노드
ros2 launch robot_bringup lidar.launch.py      # robot_bringup 패키지가 생기면
ros2 launch robot_navigation drive.launch.py

# 출발 / 정지
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /drive_node/enable std_srvs/srv/SetBool "{data: false}"

# 확인
ros2 topic echo /cmd_vel_nav
ros2 run rqt_console rqt_console               # debug 로그로 target, front 값 확인
```

`twist_mux` 없이 바로 로봇을 움직여 보려면 출력을 리매핑합니다. 처음에는 바퀴를 띄운 상태에서 시험하세요.

```bash
ros2 run robot_navigation drive_node --ros-args \
  --params-file install/robot_navigation/share/robot_navigation/config/drive.yaml \
  -r cmd_vel_nav:=cmd_vel
```

## 시험

```bash
cd tests/Lidar/robot_navigation
python3 -m pytest test        # ROS 없이 노트북에서 실행 가능
```

**노트북 (ROS 2 Jazzy)**

- 단위 시험 52개 통과 (`python3 -m pytest test`)
  - 400 mm 고리 통로와 16칸 지그재그 미로에서 탐색 후 복귀 (라이다 무효값 30%, 거리 오차 1 cm 포함). 벽과 최소 거리 0.16 m 이상.
  - 모터·라이다 없이 가짜 로봇으로 ROS 전체 흐름 확인 (출발 → 탐색 → 복귀 → 정지)
- 출발 전 명령 없음, 스캔 끊김 0.5초 후 정지, Ctrl+C 정상 종료

**실기 (2026-10-26, TurtleBot3 burger + YDLIDAR X4 Pro, 400 mm 폭 통로)**

- 주행 노드를 Pi에서 실행: 60초 탐색 후 약 12초 만에 출발 위치로 돌아와 정지 (오도메트리 기준 출발 위치에서 약 10 cm). 라이다 기준 벽과 가장 가까운 점 0.15 m.
- 주행 노드를 노트북에서 실행: 스캔 끊김으로 벽에 부딪힘 (위 "지금까지 고친 문제").
- 아직 안 해 본 것: 큐브 확보 신호로 복귀, 경기장 모형 전체, 여러 번 반복한 통계. 복귀 위치 오차는 오도메트리 기준 값이라 실제 바닥 위치와 다를 수 있습니다 (눈으로 확인 필요).

## 남은 작업 (TODO)

| 항목 | 담당 |
|---|---|
| 경기장 모형에서 `drive.yaml` 값 조정 (`bubble_radius`, 속도, 거리) | B |
| 라이다 무효값(0) 처리: 10도 이상 이어지면 막힘, 정면 유효점 50% 미만이면 전진 안 함으로 바꿈. 2026-10-25 실측에서 약 240도가 무효값이 된 적이 있어 원인(가림·전원) 확인 필요 | B·C |
| `use_stamped`: twist_mux·turtlebot3 메시지 타입 확정 후 맞추기 | 팀 |
| `scan_yaw_deg`: 라이다 마운트 확정 후 `sensor_mounts.yaml`과 맞추기 | C → B |
| 시작 트리거 방식이 정해지면 `~/enable`에 연결 | 팀 (주최측 확인) |
| `~/return_home`을 큐브 확보 성공 신호(grasp_sequencer)에 연결해 타이머 복귀를 대체 | A·B |
| 임무 1·2 상태 머신, 9×9 격자 경로 재계획 | B |
| 출발 위치 도착 판단을 라이다로 보정 (오도메트리 슬립 대비) | B |
| `scan_direction`을 라이다 마운트 확정 후 `sensor_mounts.yaml`과 맞추기 | C → B |
| `/perception/cube` 구독, 0.6 m 이내에서 `/approach_cube` 액션 호출 | A·B |
| 실기 시험 통과 후 `src/robot_navigation`으로 옮기고 `robot_bringup`에 포함 | B |
