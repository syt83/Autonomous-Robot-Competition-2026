# 임무 1 Gazebo 경기장

2D 시뮬레이터([../README.md](../README.md))와 같은 로봇 코드를 Gazebo(gz sim Harmonic)에서 돌립니다.
2D와 달리 **카메라 영상을 Gazebo가 그려서 실제 큐브 검출 코드에 넣고**, 바퀴·그리퍼·큐브가 물리로 움직입니다.

규정 그림 1 배치, 로봇을 출발 칸 정중앙에 규정 화살표 방향으로 놓고 돌린 결과 (2026-10-29, 둘 다 성공, 약 5배속):

| (1,9) 출발, 80.2초 | (9,1) 출발, 79.3초 |
|---|---|
| ![(1,9) 출발](../../../docs/images/sim/mission1-gazebo-start19.gif) | ![(9,1) 출발](../../../docs/images/sim/mission1-gazebo-start91.gif) |

왼쪽은 경기장을 위에서 본 화면입니다. 규정상 바닥과 장애물이 같은 회색이라 GIF에서만 장애물 칸을 어둡게, 출발 칸을 초록으로 칠했습니다.
오른쪽 위는 로봇 카메라이고, 초록 상자는 검출 코드가 큐브로 확정한 후보입니다. 큐브에 다가가 잡는 구간은 느리게 보여 줍니다.

| 로봇 코드 (그대로 사용) | Gazebo에서 받는 것 |
|---|---|
| `robot_navigation/grid_nav.py` 격자 주행 | 라이다 `/scan`(실제 장착처럼 뒤로 돈 순서로 바꿔 넣음), 바퀴 오도메트리 `/odom` |
| `cube_detector` HSV 검출·검증 게이트·시간 필터 (`hsv.yaml`, `gate.yaml`) | 카메라 `/camera/image` 640×480 |
| `cube_perception/approach.py` 큐브 접근 | 위 두 결과 |
| `config/gripper.yaml` 열림·닫힘 위치, 속도, 잡음 판정(`grasp_margin`) | 도는 집게 관절 각도 |

## 설치와 실행

```bash
sudo apt install ros-jazzy-ros-gz        # Gazebo Harmonic + ROS 연결 (한 번만)
source /opt/ros/jazzy/setup.bash
ros2 launch tests/sim/gazebo/mission1.launch.py                          # 무작위 배치, Gazebo 창 + 카메라 창
ros2 launch tests/sim/gazebo/mission1.launch.py layout:=example          # 규정 그림 1 배치
ros2 launch tests/sim/gazebo/mission1.launch.py seed:=7 light:=yellow    # 배치 고정, 노란 조명
ros2 launch tests/sim/gazebo/mission1.launch.py seed:=7 gui:=false show_camera:=false   # 창 없이, 끝나면 종료
ros2 launch tests/sim/gazebo/mission1.launch.py layout:=mini start:=1,5   # 미니맵 5×5칸, 장애물 3개 (실물 비교용)

# 녹화해서 GIF 만들기 (위 GIF를 만든 명령)
ros2 launch tests/sim/gazebo/mission1.launch.py layout:=example start:=1,9 exact_start:=true gui:=false show_camera:=false record:=$HOME/rec19
python3 tests/sim/gazebo/make_gif.py $HOME/rec19 -o docs/images/sim/mission1-gazebo-start19.gif --width 640 --step 4 --title '규정 그림 1 배치, (1,9) 출발'
```

| 인자 | 내용 |
|---|---|
| `layout` | `random`(기본), `example`(규정 그림 1), `mini`(5×5칸 미니맵, 아래 "미니맵") |
| `seed` | 배치 고정. `-1`(기본)이면 매번 다르고 터미널에 seed를 찍는다. 같은 seed면 2D 시뮬레이터와 배치가 같다 |
| `start` | `random`, `1,9`, `9,1`. 미니맵은 `1,5`, `5,1` |
| `light` | `normal`, `bright`, `yellow`, `bright_yellow`, `dim` |
| `show_camera` | 로봇 카메라 영상과 검출 상자 창 (초록: 게이트 통과, 주황: 탈락) |
| `gui` | `false`면 Gazebo 창 없이 서버만 돌리고, 판이 끝나면 모두 내린다 |
| `exact_start` | `true`면 출발 자세 오차(±3 cm, ±10도) 없이 몸체를 칸 정중앙에, 규정 그림 1 화살표 방향으로 놓는다 |
| `record` | 녹화 폴더. 머리 위 카메라 프레임(모의 시간 0.25초 간격)마다 위 화면, 로봇 카메라, 단계를 남긴다. `make_gif.py`로 GIF를 만든다 |
| `trace` | 주행 기록(json lines) 경로. 디버그용 |

진행 상황과 결과(성공, 실패 이유)는 터미널에 나옵니다. 시간은 모의 시간입니다.

## 미니맵 (실물 비교용, 규정 아님)

같은 코드가 시뮬레이션과 실물에서 얼마나 다르게 움직이는지 보려고, 실물로 꾸미기 쉬운 작은 경기장을 둔다.
칸 크기(400 mm), 벽·블록 높이와 색은 대회와 같고 칸 수와 장애물만 줄였다. 배치는 [../arena.py](../arena.py)의 `MINI`.

```
row 5  S . . . .     S: 출발 (1,5), 남쪽(아래)을 보고 출발 / (5,1)은 반대편 출발 칸이라 비운다
row 4  . # # . .     #: 장애물 (2,4), (3,4), (4,2)
row 3  . . C . .     C: 큐브 (3,3)
row 2  . . . # .
row 1  . . . . S
     col 1 2 3 4 5
```

| 물체 | 칸 (col, row) | 중심 좌표 (m), 원점은 왼쪽 아래 바깥 벽 모서리 |
|---|---|---|
| 바닥 | 5 × 5칸 | 2.0 × 2.0 m, 바깥 벽 높이 200 mm |
| 장애물 | (2,4), (3,4), (4,2) | (0.6, 1.4), (1.0, 1.4), (1.4, 0.6). 블록 400 × 400 × 200 mm |
| 큐브 | (3,3) | (1.0, 1.0) |
| 로봇 출발 | (1,5) | 몸체 중심 (0.2, 1.8), 남쪽(−y)을 본다 |

- 장애물이 점대칭이 아니어서 미니맵일 때만 주행 설정을 `grid_size 5`, `goal_cell 2`, `symmetric 0`으로 바꾼다
  ([mission1_node.py](mission1_node.py)). 대회용 `grid_nav.yaml`은 그대로다.
- 출발 칸에서 큐브 쪽 대각선이 막혀 있어, 로봇은 왼쪽으로 내려가 돌아서 큐브를 본다.

## 경기장과 로봇

경기장은 [make_world.py](make_world.py)가 실행할 때마다 만듭니다.

| 항목 | 값 | 근거 |
|---|---|---|
| 바닥·외벽·장애물 | 회색 RGB(127,127,127), 벽 높이 200 mm, 블록 400×400×200 mm | 규정 정리 3장 |
| 노란 선 | 바깥 한 칸 링의 안쪽 테두리(임무 2 탈락 경계). 폭 20 mm는 가정 | 규정 정리 그림 B, 9번 |
| 큐브 | 무광 빨강 RGB(255,0,0), 50 mm, 100 g, (5,5) 중앙 | 규정 정리 3장 |
| 구동 | 터틀봇3 Burger: 바퀴 반지름 33 mm, 간격 160 mm, 뒤 볼 캐스터. 바퀴 축이 라이다 중심보다 32 mm 앞 | Burger 규격, 측면 사진(약 29 mm) |
| 몸체 | 가로 179 mm, 세로 255 mm, 라이다 중심이 그리퍼 끝에서 뒤로 164 mm | robot-status.md |
| 라이다 | 바닥에서 150 mm, 430점, 10 Hz, 잡음 1 cm | X4 Pro, 높이는 사진 추정 |
| 카메라 | 높이 110 mm, 아래로 21.75°, 라이다 앞 125 mm, 왼쪽 61 mm, fx 605.2(화각 55.7°) | camera.yaml, 측면 사진(약 126 mm) |
| 그리퍼 | 왼쪽 집게 고정, 오른쪽 집게가 서보로 돈다(SO-ARM 팔로워 구성). 서보 1756(맞닿음)~2637(활짝)을 관절 각도로 옮김 | robot-status.md, gripper.yaml |

그리퍼 동작은 `gripper_node`와 같습니다. 출발할 때 `open_position`까지 열고, 접근이 잡을 자리라고 하면 `speed`(600단계/초)로
`close_position`을 향해 닫습니다. 멈춘 위치가 `grasp_margin`(150단계) 이상 덜 닫혔으면 잡은 것, 아니면 빈손으로 다시 열고 찾습니다.
출발 칸에 도착하면 `drive_node`처럼(`drive.yaml` `release_at_home: true`) 멈춘 뒤 그리퍼를 열어 큐브를 내려놓고,
0.5초 뒤 큐브가 출발 칸 안에 있으면 성공으로 봅니다. 그리퍼 값(`torque_limit` 140, `creep_distance_m` 0.28 등)은 실행할 때
`gripper.yaml`, `approach.yaml`에서 읽으므로 따로 맞출 것이 없습니다. 다만 잡는 힘은 아래 가정처럼 시뮬레이션 결과에 영향이 없습니다.

실제와 다른 점(가정):

- 도는 집게의 축 위치는 "50 mm 큐브를 잡으면 서보 2105"에 맞춰 계산했다. 집게 모양은 단순한 막대다.
- 잡은 뒤에는 큐브를 몸체에 고정 관절로 붙인다. 시뮬레이션 마찰만으로는 복귀 중 큐브가 빠지기 쉬워서다.
  그래서 쥐는 힘(`torque_limit`, `hold_load_max`)이 충분한지는 이 시뮬레이션으로 알 수 없다.
- 카메라는 왜곡, 자동 노출, 자동 화이트밸런스가 없다. 검출 코드에는 Gazebo 카메라에 맞춘 내부 파라미터
  (fx = fy = 605.2, 주점 가운데, 왜곡 0)를 넣고 장착 값(높이, 기울기, 렌즈 좌우)은 camera.yaml 그대로 쓴다.
- 상대 로봇은 없다.
- VS Code가 snap으로 설치돼 있으면 그 터미널의 snap 환경 변수 때문에 Gazebo 창이 `symbol lookup error`로 죽는다.
  launch 파일이 그 변수(GTK_PATH, GIO_MODULE_DIR, LOCPATH 등)를 빼고 띄운다.
- 이 PC에서는 `gz sim --headless-rendering`(EGL)로 띄우면 라이다가 뒤쪽 90도만 돌려준다. 그래서 `gui:=false`도
  화면 렌더링을 쓰는 서버 모드(`-s`)로 띄운다.

## 결과

2026-10-29, 규정 그림 1 배치, 출발 칸 정중앙(`exact_start:=true`): (1,9) 출발 80.2초, (9,1) 출발 79.3초로 둘 다 성공.
그리퍼는 둘 다 첫 시도에 잡았다(472, 482단계 덜 닫힘).

2026-10-29, 무작위 배치, 조명 normal, `gui:=false`:

| seed | 결과 | 모의 시간 |
|---|---|---|
| 0 | 성공 | 75.8 s |
| 1, 3, 4, 5, 6, 7, 8, 9 | 모두 성공. 그리퍼는 모두 첫 시도에 잡음 | 37.6 ~ 44.7 s |
| 2 (아래 수정 뒤, 창 띄워서) | 성공 | 53.0 s |

2026-10-30, 창 띄워서: 무작위 배치 seed 6634(장애물 20칸) 50.1초, seed 1685(가운데 둘레 장애물 24칸) 40.6초,
미니맵(`layout:=mini start:=1,5`) 27.2초로 모두 성공. 그리퍼는 모두 첫 시도에 잡았다.

2026-10-30, main 최신화(#40 그리퍼 `torque_limit` 140·`creep_distance_m` 0.28, #41 출발점에서 큐브 놓기) 뒤, 창 띄워서:
미니맵 28.9초, seed 1685 42.3초로 둘 다 성공. 출발 칸에서 그리퍼를 열어 놓은 큐브는 라이다 앞 약 15 cm, 출발 칸 안에 있었다.

추정 자세 오차는 성공한 판에서 1 cm 안쪽이었습니다. 시험하면서 찾아 고친 것:

- 잡은 큐브를 바닥에 닿은 채 몸체에 붙였더니 큐브가 로봇 무게를 받아 제자리 회전이 멈추고 바퀴만 헛돌았다.
  오도메트리가 50도 넘게 어긋나 "경로 없음"으로 끝났다 (seed 2). 붙이기 전에 큐브를 4 mm 띄운다. 시뮬레이션에서만 생기는 문제다.
- **빈손으로 닫힌 뒤 다시 찾지 못했다 (seed 2, 실제 로봇에도 해당).** 큐브가 왼쪽으로 3.3 cm 어긋난 채 들어와
  고정 집게 끝에 걸려 앞으로 밀렸다. 그 뒤 큐브가 렌즈 바로 앞 사각지대에 있어 제자리 회전으로는 보이지 않았고,
  주행 쪽 SEARCH가 앞서 돈 각도를 이어 세어 3초 만에 실패했다.
  → `grid_nav.resume_search()`: 빈손이면 `retry_backup_m`(0.2 m) 물러나 중앙 앞 칸 중심부터 다시 찾는다 (`max_retries` 3번).
- 미니맵 첫 실행이 0.2초 만에 "바깥 벽 두 면을 찾지 못함"으로 끝났다. 앞 실행의 `parameter_bridge`가 남아 스캔이 두 번씩
  들어왔고, 로봇이 바닥에 내려앉는 중의 첫 스캔 5장으로 벽을 맞췄다. 멈춘 뒤 같은 칸의 스캔으로는 맞춰졌다.
  → 노드가 첫 스캔 뒤 1초(`SETTLE_S`, 모의 시간) 기다렸다 출발한다. 다시 띄우기 전에 남은 `parameter_bridge`가 없는지 본다.

확인할 것 (실기):

- 고정 집게 안쪽 면이 로봇 중심선 왼쪽 약 40 mm(앞 사진 추정)라면, 큐브를 가운데(y = 0)로 겨눌 때 왼쪽 여유가 15 mm뿐이다.
  실제 집게 위치를 재 보고, 여유가 작으면 접근 목표를 오른쪽으로 조금 옮기는 것을 검토한다.
