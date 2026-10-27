# robot_navigation

LiDAR만으로 벽과 장애물을 피해 주행하는 반응형 주행 노드입니다. 맵·SLAM·Nav2 없이 동작합니다. ([README](../../../README.md) B 담당: "SLAM은 쓰지 않는 구조")

기본 동작(`planner: wall`)은 **오른쪽 벽을 따라 탐색하다가, 큐브를 잡았다는 신호(`~/return_home`)가 오면 180도 돌아 왼쪽 벽을 따라 출발 위치로 돌아와 멈추는 임무**입니다. 큐브 접근·그리퍼는 `tests/camera`의 `approach_node`가 맡고, 그리퍼가 닫혀 잡은 것을 확인하면 이 서비스를 부릅니다. 큐브 없이 시험할 때만 `explore_time`으로 시간 복귀를 켤 수 있습니다. 시간 복귀(60초)는 2026-10-26 실기에서 확인했고, 큐브 확보 신호 복귀는 노트북에서 가짜 센서로만 확인했습니다 ([시험](#시험) 참고).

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

- 출발하면 오른쪽 벽을 따라 탐색하고, 큐브 확보 신호(`~/return_home`)가 오면 출발 위치로 돌아와 스스로 멈춥니다. 큐브 없이 복귀까지 보려면 `ros2 service call /drive_node/return_home std_srvs/srv/Trigger`로 직접 신호를 보냅니다.
- 2번에서 `waiting for service to become available...`만 계속 나오면 `ROS_DOMAIN_ID`가 30이 아니거나 Pi의 launch가 꺼진 것입니다. `ros2 service list | grep drive_node`로 `/drive_node/enable`이 보이는지 확인합니다.
- 노트북에서 `drive_node`를 따로 띄우지 마세요. Pi와 동시에 명령을 내면 충돌합니다.
- 정지 신호는 와이파이가 끊기면 늦게 먹을 수 있습니다. 로봇 옆에서 전원을 직접 끌 수 있게 해 두세요.
- 위 2·3번은 이 저장소를 받았다면 `./scripts/start.sh`, `./scripts/stop.sh`로도 실행할 수 있습니다.

## 파일 구성

| 파일 | 내용 |
|---|---|
| `robot_navigation/wall_follower.py` | 벽 따라가기 (기본). 오른쪽·왼쪽 벽, 안쪽·바깥쪽 모서리 처리. ROS 의존 없음 |
| `robot_navigation/mission.py` | 임무: 탐색 → (180도 회전 → 벽 따라 복귀 \| 지도 최단 경로 복귀) → 출발 위치 정지. ROS 의존 없음 |
| `robot_navigation/homing.py` | 출발 지점 정밀 도착: 출발 스캔을 저장하고 돌아올 때 ICP로 출발 기준 위치를 잰다. numpy 사용 |
| `robot_navigation/map_return.py` | 지도 복귀: 점유 격자 지도, 스캔-지도 맞추기(자세 보정), A* 경로, 경로 따라가기. numpy 사용. 기본은 꺼짐(`map_return: 0`) |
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
| 코너 선회 (FOLLOW 중) | 정면이 `corner_start`(0.35 m) 안이고, 오른쪽 벽이 앞옆(45도)까지 이어지고, 벽을 잡은 지 `corner_settle`(1.5초) 이상 | 멈추지 않고 감속하면서 정면이 가까워질수록 왼쪽으로 더 돈다. 막히는 순간에는 이미 코너를 돌고 있어 INNER 제자리 회전이 짧아진다. `corner_start: 0`이면 끄고 이전처럼 멈춰서 돈다 |
| OUTER | 따라가던 벽이 끊김 (바깥 모서리) | 반지름 `wall_dist` 원을 그리며 벽 쪽으로 돌아 들어감 |

### 시험 임무 (`mission.py`)

| 단계 | 내용 |
|---|---|
| EXPLORE | 오른쪽 벽 따라가기. `~/return_home`이 올 때까지 계속 (`explore_time: 0`, 기본값). 0보다 크면 그 시간(초) 뒤에도 복귀 |
| TURN | 오도메트리 yaw로 제자리 180도 회전 |
| RETURN | 왼쪽 벽 따라가기. 나갈 때 오른쪽에 둔 벽을 왼쪽에 두므로 온 길을 거꾸로 되짚음 |
| APPROACH | 출발 위치가 0.8 m 안이고 그 방향이 트여 있으면 오도메트리로 직접 감. 막히면 3초간 벽 따라가기 후 재시도 |
| DONE | 출발 위치 `home_tolerance`(1 cm) 안에서 정지. 오도메트리 기준이라 실제 바닥 위치는 슬립만큼 어긋날 수 있음 |

복귀 방식은 `map_return`으로 고른다. 기본(0)은 위의 TURN → RETURN → APPROACH이고, 1이면 아래 지도 복귀를 쓴다.

- 출발 위치는 `~/enable` 호출 시점의 오도메트리 위치입니다. 오도메트리 오차는 APPROACH 진입·도착 판단에만 영향을 줍니다.
- `~/return_home`(Trigger)을 부르면 EXPLORE 중에 바로 복귀를 시작합니다. 큐브 확보 신호를 연결할 자리입니다 (TODO).
- `planner: wall`은 `/odom`이 들어오기 전에는 출발을 거부합니다.

## 지도 복귀 (`map_return: 1`, 시뮬레이션 확인, 실기 전)

갔던 길을 그대로 되짚는 대신, 탐색하는 동안 지도를 만들어 두었다가 복귀할 때 지도에서 최단 경로를 계획해 빠르게 돌아온다. 막다른 길에 들어갔던 것이나 같은 자리를 돈 것은 다시 가지 않는다.

| 단계 | 내용 |
|---|---|
| 지도 | 오도메트리 좌표의 점유 격자(5 cm). 라이다 광선이 지나간 칸은 빈 곳, 끝 칸은 벽. 탐색하는 동안 스캔마다 갱신 (`mission.py` EXPLORE) |
| 자세 보정 | 오도메트리로 예측한 자세 주변(±12 cm, ±6도)에서 지금 스캔이 지도의 벽에 가장 잘 맞는 자세를 찾아 보정. 출발 지점이 가까워지면 아래 "출발 지점 정밀 도착"의 값으로 바꾼다 |
| 경로 | 본 적 있는 빈 칸만, 벽에서 0.15 m 이상 떨어진 칸으로 A*. 벽에 가까울수록 비용을 더해 통로 가운데를 선호하고, 통로 가운데에서는 직선으로 이어 코너를 가로지른다 |
| 따라가기 | 경로 위 0.18 m 앞의 점을 향해 조향. 직선에서는 `return_speed`(0.22 m/s)까지, 앞 경로가 꺾이거나 정면이 가까우면 감속. 목표 방향이 70도 넘게 틀어지면 제자리에서 먼저 돈다 |
| 실패 | 경로가 없거나 5초 동안 못 움직이면 갔던 길을 벽 따라 되짚는 방식으로 바꾼다 (로그: `지도 복귀 실패`) |

켜려면 `config/drive.yaml`에서 `map_return: 1.0`으로 바꾸고 노드를 다시 띄운다. 설정은 모두 `drive.yaml`의 "지도 복귀" 항목에 있다.

### 출발 지점 정밀 도착 (`homing.py`, 벽 되짚기·지도 복귀 모두 사용)

오도메트리는 주행하는 동안 어긋나고 지도 방식의 보정은 지도 칸(5 cm)보다 정확할 수 없어서, 도착 오차가 2~4 cm(오도메트리가 어긋나면 그 이상)였다. 그래서 **출발할 때 찍은 라이다 스캔 3장을 저장해 두고, 출발 위치가 0.6 m 안으로 들어오면 지금 스캔을 그 스캔에 맞춰(ICP) 출발 지점 기준 위치를 직접 잰다.** 출발 지점 주변의 벽은 같은 자리에 있으므로 mm 단위로 맞는다. 이 값이 믿을 만하면(겹친 점 60% 이상, 오차 15 mm 이하) 오도메트리·지도 값 대신 쓰고 도착 기준을 `homing_tolerance`(4 mm)로 줄인다. 믿을 수 없으면 이전처럼 `home_tolerance`(1 cm)다.

- 큐브를 든 그리퍼처럼 출발 스캔에 없는 점은 짝이 없는 점으로 걸러진다.
- 출발 지점에서 벽이 한 방향으로만 보이면(곧은 통로 한가운데) 그 방향 위치는 보정되지 않는다. 코너·막다른 곳에서 출발하면 두 방향이 모두 보인다.
- 출발 때와 돌아올 때 출발 지점 주변 벽이 바뀌면(누가 옮김) 겹치지 않아 쓰지 않는다.

### 시뮬레이션 결과 (2026-10-27, 벽 따라가기 수정 후)

폭 40 cm 칸의 무작위 미로(4×4, 5×5, 6×6 완전 미로 24개)에서, 오른쪽 벽 따라가기로 중앙(큐브 자리)에 닿은 시점에 복귀를 시작한다. **같은 탐색 상태에서** 두 방식으로 돌아온다. 라이다는 20% 무효값·1 cm 오차, 오도메트리 오차는 3단계(없음 / 2026-10-26 실측 수준 / 그 두 배)로 넣었다. 도착 오차는 실제 위치와 출발 위치의 거리다.

| 오도메트리 오차 | 방식 | 도착(300초 안) | 평균 시간 | 평균 거리 | 벽과 최소 거리 | 실제 도착 오차 |
|---|---|---|---|---|---|---|
| 없음 | 벽 되짚기 | 23/24 | 43 s | 3.9 m | 0.114 m | 평균 3 mm (최대 7) |
| 없음 | **지도** | **24/24** | **34 s** | **3.0 m** | 0.114 m | 평균 2 mm (최대 6) |
| 실측 수준 | 벽 되짚기 | 23/24 | 40 s | 3.6 m | 0.114 m | 평균 5 mm (최대 12) |
| 실측 수준 | **지도** | **24/24** | **34 s** | **3.0 m** | 0.113 m | 평균 2 mm (최대 4) |
| 그 두 배 | 벽 되짚기 | 22/24 | 37 s | 3.3 m | 0.114 m | 평균 35 mm (최대 403) |
| 그 두 배 | **지도** | **24/24** | **34 s** | **3.0 m** | 0.115 m | 평균 2 mm (최대 5) |

- 둘 다 도착한 것끼리 짝지으면 지도 방식의 시간은 벽 되짚기의 0.91배(오차 없음), 0.93배(실측 수준), 1.05배(두 배)다. 경로가 한 줄뿐이면 두 방식이 거의 같고(최대 1.12배), 막다른 길·맴돈 구간이 있으면 훨씬 짧다(최소 0.47배). **이득은 크지 않다.** 지도 방식의 장점은 속도보다 오도메트리 오차가 커져도 같은 성능이라는 점이다.
- 지도 방식은 같은 길을 되짚지 않고 코너를 가로질러, 칸 중심을 잇는 최단 경로보다 짧다.
- 평균 속도는 약 0.09 m/s다. 최고 0.22 m/s는 직선에서만 나오고, 40 cm 칸의 코너마다 감속한다.
- 도착 오차는 둘 다 출발 지점 스캔 맞추기(`homing.py`) 덕분에 mm 단위다. 단 벽 되짚기는 출발 위치 0.6 m 안에서만 이를 쓰므로, 오도메트리가 크게 어긋나면 그 바깥에서 "도착"해 버리는 경우가 있다 (최대 40 cm).
- 이 비교는 벽 따라가기 버그를 고친 뒤 다시 한 것이다. 고치기 전에는 벽 되짚기가 12/22만 도착해 지도 방식이 시간 0.74~0.79배로 크게 앞서 보였다 (아래 "지금까지 고친 문제" 2026-10-27).
- 한 스텝 계산은 평균 2 ms, 최대 5 ms (노트북). 출발 스캔 맞추기는 출발 지점 근처에서만 돌고 20 ms 안쪽이다. Pi에서의 시간은 확인하지 못했다.

한계:
- 몸체를 앞 0.17 m·뒤 0.10 m·반폭 0.10 m 직사각형으로 보수적으로 가정했을 때 이동 중 몸체가 벽에 닿은 경우는 두 방식 모두 24개에서 0건이었다. 제자리 회전은 이 치수로는 40 cm 통로에서 닿을 수 있다. 실제 치수는 확인되지 않았다.
- 오도메트리 오차 모델과 미로는 가정이다. 실제 오도메트리는 지면 기준으로 재지 못했다. 이 미로는 벽이 모두 외벽에 이어져 있고, 경기장은 장애물 배치가 비공개이고 고리가 있을 수 있다.
- 로봇 위에서는 아직 확인하지 않았다 (큐브를 든 채 스캔, 실제 라이다 노이즈, 모터 가감속).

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
| 오른쪽으로 꺾이는 열린 길에 못 들어가고 계속 돎 (10/27 실기, 같은 입구에서 두 번) | **코너 선회 코드 버그**: `rot = max(rot, ramp × 회전)`이 ramp 0일 때도 실행돼 오른쪽(벽 쪽) 조향이 0으로 잘림. 실기 녹화에서 전진 중 오른쪽 조향 4%, 왼쪽 44%였다. 또 입구가 정면 벽 가까이(0.3 m)에 있는데 옆(90도) 광선이 벽 끝을 늦게 알아채서, 입구를 지난 뒤에야 큰 호로 돌기 시작해 정면이 막히고 INNER(왼쪽)로 되돌아감 | 조향 잘림 수정. 앞옆(45도) 광선과 스캔으로 벽 끝까지 거리(`s_end`)를 미리 알아 벽 끝에서 돌기 시작, 호의 반지름 = 정면 여유 / 2 (`door_front`, `corner_min_radius`). 시뮬레이션: 입구 0.40 m 24/36 → 36/36, 무작위 미로 중앙 도달 22/48 → 48/48 |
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
./scripts/start.sh      # 이 위치를 출발 위치로 기억하고 탐색. 큐브 확보 신호가 오면 복귀 → 정지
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

- 단위 시험 96개 통과 (`python3 -m pytest test`)
  - 코너 선회: 미로 60초 탐색에서 제자리 회전 비율이 약 10% → 3%로 줄고 16칸을 모두 돎. 벽과의 최소 거리는 기존과 비슷(0.155 m 대 0.159 m)
  - 라이다 무효값 30%·오차 1 cm에서도 출발 위치 1 cm 안(0.7~1.0 cm)에 도착 (30회)
  - 알려진 한계: 몸체를 앞 0.17 m·뒤 0.10 m·반폭 0.10 m 직사각형으로 보수적으로 가정하면, 코너 선회 뒤 제자리 회전(180도 회전, 코너)에서 몸체가 벽을 스치는 경우가 일부 생김 (기존 방식은 0). 실제 몸체 치수로 확인되지 않았으니 실기에서 코너를 지켜볼 것
  - 신호(`start_return`)가 오기 전에는 300초가 지나도 복귀하지 않고, 신호가 오면 고리 통로·미로에서 출발 위치로 돌아와 멈춤
  - 400 mm 고리 통로와 16칸 지그재그 미로에서 탐색 후 복귀 (라이다 무효값 30%, 거리 오차 1 cm 포함). 벽과 최소 거리 0.16 m 이상.
  - 모터·라이다 없이 가짜 스캔·오도메트리로 ROS 서비스 흐름 확인: 출발 전 `~/return_home` 거부, 출발 후 6초간 EXPLORE 유지, `~/return_home` 호출 시 TURN 시작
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
| 큐브를 잡은 채 실기 복귀 시험 (큐브 위치가 벽에서 떨어져 있을 때 왼쪽 벽 따라 복귀가 출발 위치까지 오는지) | A·B |
| 임무 1·2 상태 머신, 9×9 격자 경로 재계획 | B |
| 출발 위치 도착 판단을 라이다로 보정 (오도메트리 슬립 대비) | B |
| `scan_direction`을 라이다 마운트 확정 후 `sensor_mounts.yaml`과 맞추기 | C → B |
| `/perception/cube` 구독, 0.6 m 이내에서 `/approach_cube` 액션 호출 | A·B |
| 실기 시험 통과 후 `src/robot_navigation`으로 옮기고 `robot_bringup`에 포함 | B |
