# 임무 1 가상 경기장

임무 1 격자 주행([설계](../../../../docs/architecture/mission1_drive/grid-navigation.md))을 실제 로봇에 올리기 전에 노트북에서 확인하는 2D 시뮬레이터입니다.
주행·접근 판단은 **로봇에서 돌 코드를 그대로** 부르고, 센서와 몸체만 가상으로 만듭니다.

| 로봇 코드 (그대로 사용) | 내용 |
|---|---|
| `src/mission1/mission1/mission1/grid_nav.py` | 격자 맞추기, 칸 판정, A*, 경로 따라가기, 복귀 (새로 작성) |
| `src/mission1/robot_navigation/robot_navigation/map_return.py` | 스캔-지도 맞추기(`GridMap.match`)를 자세 보정에 사용 (B 코드 재사용) |
| `src/mission1/robot_navigation/robot_navigation/gap_follower.py` | 스캔 전처리, 정면 거리 (B 코드 재사용) |
| `src/mission1/cube_perception/cube_perception/approach.py` | 큐브 접근·서행·집기 판단 (A 코드 재사용) |
| `src/mission1/robot_navigation/config/drive.yaml`, `src/mission1/mission1/config/grid_nav.yaml`, `src/mission1/cube_perception/config/approach.yaml` | 설정 값을 그대로 읽음 |

## 실행

```bash
python3 src/mission1/mission1/sim/mission1_sim.py                      # 무작위 배치, 창에서 실시간으로 보기
python3 src/mission1/mission1/sim/mission1_sim.py --layout example     # 규정 그림 1 배치
python3 src/mission1/mission1/sim/mission1_sim.py --seed 28 --speed 3  # 배치 고정, 3배속
python3 src/mission1/mission1/sim/mission1_sim.py --runs 80 --speed 20   # 창으로 80판 차례로, 끝에 요약
python3 src/mission1/mission1/sim/mission1_sim.py --runs 100 --headless  # 창 없이 100판, 성공률
```

| 옵션 | 내용 |
|---|---|
| `--layout random\|example` | 무작위 배치(기본) 또는 규정 그림 1 |
| `--seed N` | 배치·잡음 고정. 없으면 매번 다르고 터미널에 seed를 찍는다 |
| `--start random\|1,9\|9,1` | 출발 칸 |
| `--odom 0\|1\|2` | 오도메트리 오차 수준 (1 = 2026-10-26 실측 수준) |
| `--random-heading` | 출발 방향을 벽 두 방향 중 무작위로 (기본은 규정 그림 1 방향) |
| `--max-return M` | 라이다가 M m보다 먼 점은 0(반사 없음)으로 돌려준다. 2026-11-04 대회장은 1.6 m 너머 반사가 없었다 |
| `--gap-set KEY=VAL` | drive.yaml 값을 이번 실행에서만 바꾼다. 예: `--gap-set min_front_valid_ratio=0.5` |
| `--speed X` | 화면 배속 |

창에서 스페이스는 일시정지, `q`는 종료입니다. ROS 없이 Python(numpy, matplotlib, PyYAML)만 있으면 됩니다.

화면: 파란 사각형이 실제 로봇(흰 선은 그리퍼), 주황 점선이 로봇이 추정한 자기 위치, 주황 파선이 계획 경로, 하늘색 점이 라이다, 빨간 빗금이 "막힌 칸" 판정, 연두가 "빈칸" 판정, 노란 부채꼴이 카메라 시야입니다.

## 가상 경기장과 로봇

| 항목 | 값 | 근거 |
|---|---|---|
| 경기장 | 3.6 × 3.6 m, 9 × 9칸, 벽 높이 200 mm | 규정(안) 3장 |
| 장애물 | 400 × 400 × 200 mm 블록. 1~5칸 직선 조각을 (5,5) 기준 점대칭으로 12~26칸. 붙어서 벽을 이룰 수 있다 | 규정 3장, 그림 1(20칸, 3열 4~9행이 이어진 벽) |
| 배치 조건 | 두 출발 칸과 (5,5)는 비우고, 출발 칸에서 중앙까지 길이 있어야 한다 | 규정 4장 |
| 큐브 | 50 mm, (5,5) 중앙 | 규정 3장 |
| 출발 | (1,9)는 남쪽, (9,1)은 북쪽을 보고, 몸체를 칸 가운데에 ±3 cm, ±10도로 놓음 | 규정 그림 1 화살표 |
| 로봇 | 가로 190 mm(넓은 바퀴), 세로 255 mm, 라이다 중심이 그리퍼 끝에서 뒤로 164 mm | [robot-status.md](../../../../docs/robot/robot-status.md) 실측 |
| 라이다 | 430점, 10 Hz, 거리 잡음 1 cm, 무효점 10%. 장착이 뒤로 돌아가 좌우가 뒤집힌 순서(실제와 같음) | drive.yaml `scan_yaw_deg`, `scan_direction` |
| 카메라 | 시야 69도, 렌즈 앞 0.12~2.5 m, 벽·장애물에 가리면 못 봄, 거리 잡음 1.5% | camera.yaml, D435i 컬러 |
| 오도메트리 | 이동·회전 비율 오차 + 잡음 | `test/sim.py` `DriftOdometry` |

실제와 다른 점(가정):

- 회전 중심을 라이다 중심으로 두었다. 바퀴 축 위치는 아직 재지 않았다 (robot-status.md 확인 항목).
- 카메라 렌즈가 라이다 중심 앞 0.125 m에 있다고 두었다. 실측이 아니라, 서행 0.24 m 뒤 큐브가 그리퍼 안에 들어온다는 실기 결과(2026-10-27)에 맞춘 값이다.
- 그리퍼는 큐브 중심이 집게 안(끝에서 6.5 cm 깊이, 좌우 ±3.5 cm)에 있으면 잡힌다고 본다.
- 바퀴 미끄러짐, 가속 제한, 카메라 지연, 조명은 없다. 몸체가 벽에 닿으면 그 자리에 멈춘다.
- **상대 로봇은 없다.** 상대가 큐브를 먼저 가져가거나 길을 막는 경우는 아직 시험하지 않았다.

## 결과 (2026-10-29)

| 조건 | 판 수 | 성공 | 충돌 | 걸린 시간 |
|---|---|---|---|---|
| 무작위 배치, 오도메트리 실측 수준 | 100 | 100 | 0 | 평균 51초, 최대 86초 |
| 무작위 배치, 오도메트리 오차 2배 | 40 | 40 | 0 | 평균 48초 |
| 무작위 배치, 출발 방향 무작위 | 40 | 40 | 0 | 평균 51초 |
| 규정 그림 1 배치 | 10 | 10 | 0 | 평균 82초 |

성공 = 큐브를 잡아 출발 칸까지 가져와 멈춤. 추정 위치 오차는 대부분 1 cm 안이었다. 경기 시간은 10분이다.

시험하면서 고친 것:

- 출발 칸 옆 통로 건너 장애물 벽(0.57 m)을 바깥 벽으로 골라 격자가 90도 틀어졌다 → 바깥 벽 후보를 0.4 m 안으로 (`fit_wall_max`).
- 바깥 벽과 장애물 줄 사이 400 mm 통로에서 출발하면 둘 중 어느 것이 바깥 벽인지 모양만으로 가를 수 없었다 → 로봇 뒤·오른쪽 직선을 고른다 (`fit_back_right`, 규정 그림 1 출발 방향 기준). 출발 방향 규정이 다르면 이 값을 바꿔야 한다.
- 장애물 모서리 근처 라이다 점이 옆 빈칸을 막힌 칸으로 만들었다 → 격자선 위 점만, 광선이 들어간 쪽 칸에 넣는다 (`face_tol`).
- 칸에 막 들어선 채 다음 칸으로 꺾어 장애물 모서리에 걸렸다 → 지금 칸 중심을 지나서 꺾는다.
- 막혀서 못 움직이면 앞 칸을 바로 막힌 칸으로 만들어 길이 없어졌다 → 먼저 뒤로 물러났다 다시 계획하고, 같은 칸 앞에서 두 번 막히면 그때 막는다. 길이 없어지면 푼다.
- 큐브 앞 0.55 m 아무 데서나 멈춰 돌다 옆 장애물에 닿았다 → 큐브 칸 바로 앞 칸 중심까지 가서 큐브 쪽을 본다.

## 시험

`src/mission1/mission1/test/test_grid_nav.py`가 출발 격자 맞추기, 칸 지도, 무작위 배치 조건, 가상 경기장 임무 5판을 확인합니다.

```bash
cd src/mission1/mission1 && python3 -m pytest -q test/test_grid_nav.py
```

## 아직 안 한 것

- ROS 노드 연결: `grid_nav.py`는 ROS에 의존하지 않는 모듈이다. `drive_node`의 `planner`로 붙일지는 B와 합의한 뒤 정한다.
- 실제 로봇 시험: [grid-navigation.md](../../../../docs/architecture/mission1_drive/grid-navigation.md) 11장 순서대로, 출발 격자 맞추기부터 실물로 확인한다.
- 상대 로봇, 큐브를 빼앗긴 경우.
