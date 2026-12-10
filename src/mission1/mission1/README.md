# 임무 1: 격자 주행과 큐브 운반

임무 1의 격자 주행 코드, 설정, 시뮬레이션을 모은 폴더입니다. 로봇은 경기장 중앙의 큐브를 찾아 잡고 출발 칸으로 돌아옵니다.

자세한 설계 근거는 [grid-navigation.md](../../../docs/architecture/mission1_drive/grid-navigation.md)를 보세요. 기준점을 바퀴 축으로 바꾼 결과는 [axle-reference.md](../../../docs/architecture/mission1_drive/axle-reference.md)에 있습니다.

## 폴더 구성

```
src/mission1/mission1/
├── mission1/grid_nav.py       격자 주행 알고리즘 (ROS에 의존하지 않음)
├── config/grid_nav.yaml       대회 규격 설정
├── config/grid_nav_mini.yaml  미니맵 설정 (grid_nav.yaml 위에 덮어씀)
├── test/test_grid_nav.py      단위 테스트
├── scripts/mission1.sh        실물 실행 (ready, go, stop)
└── sim/
    ├── mission1_sim.py        2D 시뮬레이터
    ├── arena.py               경기장과 장애물 배치
    └── gazebo/                Gazebo 시뮬레이션
```

ROS 패키지 이름은 `mission1`입니다.

**같은 `src/mission1/` 안의 다른 패키지에 있는 코드**

| 파일 | 역할 |
|---|---|
| [drive_node.py](../robot_navigation/robot_navigation/drive_node.py) | 주행 ROS 노드. `planner: grid_nav`일 때 `grid_nav.py`를 부름 |
| [gap_follower.py](../robot_navigation/robot_navigation/gap_follower.py) | 라이다 스캔 전처리, 정면 거리 |
| [homing.py](../robot_navigation/robot_navigation/homing.py) | 라이다 점 변환 |
| [map_return.py](../robot_navigation/robot_navigation/map_return.py) | 스캔을 벽 지도에 맞추기 |
| [drive.yaml](../robot_navigation/config/drive.yaml) | 주행 노드 설정 (몸체 폭 등) |
| [approach.py](../cube_perception/cube_perception/approach.py), [approach.yaml](../cube_perception/config/approach.yaml) | 큐브 접근 |
| [gripper.yaml](../cube_perception/config/gripper.yaml) | 그리퍼 설정 |
| [mission_test.launch.py](../cube_perception/launch/mission_test.launch.py) | 실물 전체 실행 |

## 실행 방법

명령은 모두 저장소 루트(`~/robot_ws`)에서 실행합니다.

### Gazebo 시뮬레이션

ROS 2 Jazzy와 Gazebo Harmonic이 필요합니다. 패키지를 빌드하지 않아도 저장소의 코드를 바로 읽습니다.

```bash
source /opt/ros/jazzy/setup.bash

# 대회 규격, 무작위 배치
ros2 launch src/mission1/mission1/sim/gazebo/mission1.launch.py

# 대회 규격, 규정 그림 1 배치
ros2 launch src/mission1/mission1/sim/gazebo/mission1.launch.py layout:=example

# 대회 규격, 장애물 직접 지정 (점대칭은 직접 맞춤)
ros2 launch src/mission1/mission1/sim/gazebo/mission1.launch.py start:=9,1 \
  blocks:="2,3 2,4 2,6 2,7 2,8 3,5 3,6 4,2 5,2 5,4 5,6 5,8 6,8 7,4 7,5 8,2 8,3 8,4 8,6 8,7"

# 미니맵 (5 × 5칸)
ros2 launch src/mission1/mission1/sim/gazebo/mission1.launch.py layout:=mini start:=5,1 blocks:="4,1 4,2 3,2"
```

| 옵션 | 내용 |
|---|---|
| `layout:=random\|example\|mini` | 무작위(기본), 규정 그림 1, 미니맵 |
| `seed:=N` | 배치 고정 |
| `start:=1,9` 또는 `9,1` | 출발 칸. 미니맵은 `1,5` 또는 `5,1` |
| `blocks:="x,y x,y ..."` | 장애물 칸 직접 지정 |
| `cube_offset:="dx,dy"` | 큐브를 칸 중앙에서 옮김 (m) |
| `miss_pull:="횟수,거리"` | 시험용: 닫기 직전 큐브를 앞으로 빼서 빈손 유도 |

끝나면 터미널에 `결과: 성공 (OO초, 모의 시간)`이 나옵니다. 옵션 전체와 문제 해결은 [gazebo/README.md](sim/gazebo/README.md)를 보세요.

### 2D 시뮬레이션

ROS 없이 Python(numpy, matplotlib, PyYAML)만으로 돕니다.

```bash
python3 src/mission1/mission1/sim/mission1_sim.py                      # 무작위 배치
python3 src/mission1/mission1/sim/mission1_sim.py --layout example     # 규정 그림 1 배치
python3 src/mission1/mission1/sim/mission1_sim.py --seed 28 --speed 3  # 배치 고정, 3배속
python3 src/mission1/mission1/sim/mission1_sim.py --runs 80 --speed 20 # 80판 연속, 끝에 요약
```

창에서 스페이스는 일시정지, `q`는 종료입니다. 옵션 전체는 [sim/README.md](sim/README.md)를 보세요.

VS Code 터미널에서 창이 뜨지 않고 snap 관련 오류가 나면 앞에 환경 변수를 빼고 실행합니다.

```bash
env -u GTK_PATH -u GTK_EXE_PREFIX -u GTK_IM_MODULE_FILE -u GDK_PIXBUF_MODULE_FILE \
  -u GDK_PIXBUF_MODULEDIR -u GIO_MODULE_DIR -u GSETTINGS_SCHEMA_DIR -u LOCPATH \
  python3 src/mission1/mission1/sim/mission1_sim.py
```

### 실물

노트북에서 명령 두 개면 됩니다. 코드를 바꿨을 때만 먼저 Pi로 올립니다.

```bash
src/mission1/deploy_to_pi.sh pi@<Pi IP>        # 코드를 바꿨을 때만

src/mission1/mission1/scripts/mission1.sh ready pi@<Pi IP>    # 준비. 로봇은 움직이지 않음
src/mission1/mission1/scripts/mission1.sh check               # 출발 전 점검 (오래 기다렸으면)
src/mission1/mission1/scripts/mission1.sh go                  # 출발 신호
```

| 명령 | 하는 일 |
|---|---|
| `ready` | 이전 실행을 정리하고 파이프라인을 띄운 뒤, 출발 신호를 받을 수 있을 때까지 기다림. Pi의 linger를 확인하고, 경기 끝(`stop`)까지 Pi 시계 동기화를 끔 |
| `ready mini` | 미니맵 설정으로 띄움 |
| `check` | `go`와 같은 길로 접속해 파이프라인과 출발 서비스가 살아 있는지만 봄. 로봇은 움직이지 않음. ready 연결이 끊겨 있으면 새로 열어 둠 |
| `go` | 출발 신호를 보내고 끝남. ready 연결이 끊겨 있으면 새로 접속하고, 보내는 중 끊기면 한 번 더 보냄 (두 번째 신호는 노드가 무시). 파이프라인이 없으면 바로 실패를 알림. 파이프라인은 ssh를 모두 닫아도 계속 돎 |
| `stop` | 로봇을 멈추고 파이프라인을 내림. Pi 시계 동기화를 다시 켬. Wi-Fi가 끊겨 있으면 여러 번 다시 시도함. 연습용 |

ROS 통신은 Pi 안에서만 한다 (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`). 노트북에서 Pi 토픽은 보이지 않는다.

Pi 주소는 한 번 적으면 기억합니다(`~/.mission1_pi`). 주소가 바뀌면 다시 적어 주세요. `ready`는 파이프라인을 `mission1-pipeline` 시스템 서비스로 띄우므로 Pi에 비밀번호 없는 sudo가 필요합니다.

**`ready`가 이상하게 실패할 때 (임시 대처)**

Pi가 파일을 가끔 틀리게 읽는 문제가 있습니다(2026-11-01 확인, 원인 미확정). 파일은 멀쩡한데 틀린 값이 메모리 캐시에 남아, `ros2 launch`가 `KeyError: 'launch'`나 `bad marshal data`로 죽거나 `import cv2`가 세그폴트로 죽습니다. 코드를 바꾸지 말고 캐시를 비운 뒤 다시 시도합니다.

```bash
ssh pi@<Pi IP> 'sudo sh -c "echo 3 > /proc/sys/vm/drop_caches"'
src/mission1/mission1/scripts/mission1.sh ready pi@<Pi IP>
```

증상만 없애는 방법입니다. 캐시를 비워도 다시 생길 수 있으니 SD 카드를 다시 꽂거나 새 카드로 옮겨 원인을 확인해야 합니다.

**대회 때 주의할 점**

- `go` 뒤에는 PC를 logout합니다. 규정상 실행 명령 뒤 SSH나 모니터링 같은 통신을 하면 실격입니다. 그래서 `go`는 진행 상태를 보여 주지 않습니다.
- 진행 상태를 보는 `mission_start.sh`(`--quiet` 없이)는 연습 때만 씁니다.
- 시작 신호를 어떻게 보낼지(`ready`와 `go`를 나눠 보내도 되는지)는 주최측 확인이 필요합니다.

### 단위 테스트

```bash
source /opt/ros/jazzy/setup.bash
cd src/mission1/mission1 && python3 -m pytest -q test/test_grid_nav.py
```

## 알고리즘

### 전체 흐름

```
FIT     멈춘 채 벽 두 면을 찾아 격자와 로봇 자세를 정함
 ↓
GO      A*로 중앙 칸 바로 앞까지 이동 ──(이동 중 큐브를 보면 접근 노드가 넘겨받음)──┐
 ↓                                                                                    │
SEARCH  큐브 쪽을 보고 기다린 뒤, 제자리에서 한 바퀴 돌며 찾음 ─(큐브 보임)──────────┤
 ↓ 못 찾음                                                                            ↓
GO      큐브 칸에서 가까운 칸부터 돌아다니며 찾음                              접근·집기
                                                                               ↓
                              빈손 → LOOK (물러나서 다시 봄) ←───── 그리퍼 닫기 결과
                              큐브 보임 → 다시 접근 / 안 보임 → 다른 칸 탐색      ↓ 잡음
                                                                                RETURN
                                                                                  ↓
                                                                           DONE (큐브 놓기)
```

FAILED로 멈추는 경우는 격자를 못 맞췄을 때, 그리고 복귀가 아닌 단계에서 갈 칸이 하나도 없을 때입니다. 복귀 중 길이 없으면 멈춰 끝내지 않고 다시 계획합니다.

### 1. 격자 맞추기 (FIT)

출발 칸은 경기장 모서리이므로 바깥 벽 두 면이 가까이 있습니다. 좌표를 설정으로 받지 않고 벽으로 직접 계산합니다.

1. 멈춘 채 스캔 5장을 모읍니다.
2. 점을 돌려 보며 좌표가 가장 날카롭게 몰리는 각도를 찾습니다. 이 각도가 벽 방향입니다.
3. 로봇에서 40 cm 안, 길이 30 cm 이상인 직선을 바깥 벽 후보로 고릅니다.
4. 후보 두 개로 경기장을 놓아 보고, 경기장 밖(±5 cm)에 찍히는 점이 가장 적은 짝을 고릅니다. 밖 점이 5%를 넘으면 실패입니다.
5. 출발 모서리를 원점으로 `u`, `v` 축을 정합니다. 어느 출발 칸에서 시작해도 같은 좌표계로 보입니다.

### 2. 칸 지도 (CellMap)

장애물은 칸을 꽉 채우므로, 지도는 칸마다 "막힘 / 빈칸 / 모름" 중 하나만 기억합니다. 칸마다 증거값(log-odds)을 쌓아 판단합니다.

| 라이다 관측 | 증거값 변화 |
|---|---|
| 점이 격자선 ±5 cm에 찍히고, 이어지는 면의 방향이 격자선과 같음 | 그 칸에 +0.4 (점 하나당, 스캔당 최대 6점) |
| 광선이 칸 가운데를 지나감 | 그 칸에 -0.3 (스캔당 최대 4점) |

- 증거값이 **+3보다 크면 막힘**, **-2보다 작으면 빈칸**으로 확정합니다.
- 막힌 칸은 **-4보다 작아져야** 풉니다. 장애물은 고정이므로 쉽게 풀지 않습니다.
- **점대칭:** 대회 설정에서는 (5,5) 기준 반대편 칸의 증거를 합칩니다. 한쪽을 보면 반대편도 함께 알 수 있습니다. 미니맵에서는 끕니다.
- **항상 비어 있다고 보는 칸:** 내 출발 칸, 상대 출발 칸, 중앙 칸입니다. 중앙 칸은 큐브를 잡은 뒤부터 라이다 값대로 판단합니다.

### 3. 자세 추정

오도메트리로 다음 자세를 예측하고, 스캔을 아는 벽(바깥 벽과 확정된 장애물 면)에 맞춰 보정합니다. 탐색 범위는 ±10 cm, ±5도이고, 점의 30% 이상이 벽에 맞을 때만 보정합니다.

### 4. 경로 계획과 따라가기 (GO, RETURN)

- **경로:** 상하좌우와 대각선으로 움직이는 A*입니다. 대각선은 양옆 칸이 막히지 않았을 때만 갑니다. 모르는 칸은 빈칸으로 보되 비용을 1.15배로 둡니다.
- **재계획:** 0.5초마다, 그리고 지도가 바뀔 때마다 다시 계획합니다.
- **칸 중심 경유:** 칸 중심을 지나게 해서 모서리를 스치지 않게 합니다. 단, 이미 지난 중심으로는 되돌아가지 않습니다.
- **조향:** 바퀴 축이 경로를 따라갑니다. 경로에서 26 cm 앞의 점을 향합니다. 회전 속도는 `2.5 × 방향 오차`입니다. 오차가 60도를 넘으면 제자리에서 먼저 돕니다.
- **속도:** 최고 0.26 m/s이고 `cos(방향 오차)`만큼 줄입니다. 정면 50 cm 안에서 줄이기 시작해 18 cm 안이면 멈춥니다.

### 5. 막혔을 때

| 상황 | 동작 |
|---|---|
| 정면이 막힌 채 1초 못 움직임 | 뒤로 물러나고, 그 칸 사이 이동만 포기(`ban_move`)한 뒤 다른 길로 계획 |
| 정면은 비었는데 4초 못 움직임 | 뒤로 물러나 다시 계획 |
| 같은 칸 앞에서 2번 막힘 | 그 칸을 막힌 칸으로 둠. 큐브 칸과 목적지 칸은 제외 |
| 길이 없음 | 포기한 이동과 강제로 막은 칸을 풀고 다시 계획 |
| 복귀 중에도 길이 없음 | 증거가 약한 막힌 칸(증거값 0 이하)까지 풀고, 제자리에서 계속 다시 계획 |

### 6. 큐브 찾기 (SEARCH)

중앙 앞 칸에 도착하면 큐브 쪽을 보고 3.5초 기다린 뒤 제자리에서 한 바퀴 돕니다. 그래도 없으면 **큐브 칸에서 가까운 칸부터** 넓혀 가며 돌아다닙니다.

벽이 15 cm 안에 있으면(점 3개 이상) 돌지 않고 다음 칸으로 갑니다. 돌다가 블록을 밀지 않기 위해서입니다.

### 7. 큐브 접근과 집기

카메라가 큐브를 1.2 m 안에서 확정하면 접근 노드가 제어를 넘겨받습니다. 주행 코드는 그동안 지도와 자세만 갱신합니다. 속도 명령은 `twist_mux`에서 접근(우선순위 50)이 주행(10)보다 앞섭니다.

| 단계 | 내용 |
|---|---|
| ALIGN | 큐브 쪽으로 방향을 맞춤 |
| APPROACH | 큐브를 보며 다가감 |
| CREEP | 큐브가 화면 아래로 사라지기 전에 정해진 거리를 직진. 마지막 10 cm는 0.05 m/s |
| CAPTURED | 그리퍼를 닫고 잡았는지 판정 |

**빈손일 때:** 그리퍼를 다시 열고 30 cm 물러나 멈춘 채 봅니다(LOOK). 큐브가 보이면 횟수 제한 없이 다시 접근하고, 안 보일 때만 다른 칸을 찾아 다닙니다. 480초가 지나도 못 잡으면 빈손으로 복귀합니다(규정 최대 10분).

### 8. 복귀 (RETURN)

잡은 자리는 칸 중심이 아니라서 바로 돌면 옆 블록에 닿을 수 있습니다. 돌 자리가 없으면 먼저 최대 60 cm 후진한 뒤, 출발 칸까지 경로를 따라갑니다. 출발 칸 중심 4 cm 안에 들어오면 멈추고 그리퍼를 열어 큐브를 놓습니다.

## 허용 오차

| 항목 | 허용 범위 | 넘으면 |
|---|---|---|
| 경기장 벽 위치 | ±5 cm (밖 점 5%까지) | 출발 실패 |
| 출발 위치 | 바깥 벽 두 면이 라이다에서 각각 40 cm 안 | 출발 실패 |
| 장애물 면 위치 | 격자선 ±5 cm | 그 면을 장애물로 세지 않음 |

**제자리 회전의 중심은 바퀴 축입니다.** 바퀴 축은 라이다 중심보다 3.3 cm 앞에 있고(실측), 경로도 바퀴 축이 따라갑니다. 바퀴 축이 칸 중앙일 때 몸체 모서리와 벽 사이 여유는 약 3.8 cm입니다.

## 값 바꾸기

경기장 공개 뒤에는 코드와 파라미터를 바꿀 수 없으므로, 공개 전에 확정합니다.

| 바꾸려는 것 | 파일 | 값 |
|---|---|---|
| 주행 속도 | `config/grid_nav.yaml` | `speed`, `lookahead`, `k_heading` |
| 장애물 판정 | `config/grid_nav.yaml` | `face_tol`, `cell_blocked`, `cell_release` |
| 미니맵 크기 | `config/grid_nav_mini.yaml` | `grid_size`, `goal_cell`, `symmetric` |
| 큐브 접근 | `../camera/config/approach.yaml` | `engage_m`, `creep_distance_m` |
