# 임무 2 실행 안내

**처음이면 아래 ‘1. 가장 먼저 실행하기’만 따라 해도 됩니다.** 기본 시나리오 파일 하나를 실행하면 10개 상황을 순서대로 검사합니다.

이 안내의 Python 명령은 실제 로봇을 움직이지 않습니다. 화면에 로봇이 움직이는 영상 대신 `PASS`, 행동 이름, 학습 결과 등이 터미널에 출력됩니다. ROS 실기 실행과는 별개입니다.

## 1. 가장 먼저 실행하기

Python 3와 `numpy`, `PyYAML`, `pytest`가 필요합니다. 아래 파일이 없다면 임무 2 통합 브랜치 `feature/mission2-reviewed-experiments`의 코드인지 확인하세요. 이 변경은 [PR #49](https://github.com/syt83/Autonomous-Robot-Competition-2026/pull/49)에서 검토 중이며, main에 병합되기 전에는 main에서 실행할 수 없습니다.

저장소 폴더에서 터미널을 열고:

```bash
cd tests/mission2
python3 test/scenarios.py
```

기본 전략(경기 노드가 쓰는 `Mission2Controller`)과 그 시험은 `tests/mission2` 패키지로 옮겼다. 아래의 BT·MCTS·Review 실험 명령은 **`tests/Lidar/robot_navigation` 폴더 안에서** 실행합니다.

성공하면 다음과 같은 줄이 **10개** 출력됩니다.

```text
PASS free-cube-grab: APPROACH -> CAPTURE -> DEFEND
PASS opponent-grabs-then-drops: OPPONENT_CHALLENGE -> APPROACH
...
PASS sensor-dropout: SAFE_STOP -> SAFE_STOP
```

- `PASS`: 넣어준 가상 입력에서 예상 상태·소유권이 나왔다는 뜻입니다.
- `->`: 시간이 흐르며 상태가 바뀐 순서입니다. 실제 로봇을 주행시켰다는 뜻은 아닙니다.
- `AssertionError`: 예상과 다른 결과가 나왔다는 뜻입니다. 오류에 시나리오 이름·시점·예상값·실제값이 표시됩니다.
- 시나리오가 10개여도 명령은 한 번만 실행합니다. 각 시나리오는 새 제어기로 시작하므로 앞 시험 상태가 다음 시험에 이어지지 않습니다.

## 2. 파일 안에 들어 있는 시나리오 10개

| 번호 | 출력 이름 | 가정한 상황 | 예상 행동 |
|---|---|---|---|
| 1 | `free-cube-grab` | 큐브 발견 → 가까워짐 → 그리퍼 확보 보고 | 접근 → 파지 대기 → 방어 |
| 2 | `opponent-grabs-then-drops` | 상대 보유 보고 → 세 상대 모두 미보유 보고와 큐브 관측 | 상대 방향 접근 → 큐브 재접근 |
| 3 | `opponent-carrier-standoff` | 큐브를 가진 상대가 이미 가까움 | 안전거리 유지 정지 |
| 4 | `opponent-path-blocked` | 상대는 앞에 있지만 정면에 가까운 장애물 존재 | 열린 방향을 골라 상대 대응. 행동 이름은 계속 `OPPONENT_CHALLENGE` |
| 5 | `our-grab-then-loss` | 우리 확보 보고 → 유실 보고와 큐브 재관측 | 방어 → 재접근 |
| 6 | `simultaneous-ownership-claims` | 우리와 상대가 동시에 확보를 보고 | 소유권 충돌로 정지 |
| 7 | `duplicate-rival-detections` | 같은 상대 ID를 세 번 입력 | 서로 다른 세 상대라고 세지 않고 소유권 미확정 유지 |
| 8 | `four-robot-crowd` | 근처가 좁음 → 다시 공간이 생김 | 정지 대기 → 탐색 |
| 9 | `edge-overrides-cube-pursuit` | 큐브가 보여도 탈락 경계가 가까움 | 큐브 추적보다 경계 회피 우선 |
| 10 | `sensor-dropout` | LiDAR 입력이 오래됨 → 경계 입력이 오래됨 | 두 경우 모두 안전 정지 |

**이 입력은 코드가 만들어 넣습니다.** 예를 들어 5번은 실제 큐브 유실을 센서로 알아낸 시험이 아니라, ‘유실했다’는 입력을 받았을 때 전략이 바뀌는지 확인하는 시험입니다. 8번도 실제 로봇 네 대를 인식하는 시험은 아닙니다.

## 3. 행동 이름 읽는 법

| 출력 상태 | 의미 |
|---|---|
| `SEEK`, `SEARCH` | 큐브 탐색. 기본 코어는 SEEK, BT 실험은 SEARCH라는 이름 사용 |
| `APPROACH`, `CUBE_APPROACH` | 큐브로 접근 |
| `CAPTURE`, `CAPTURE_REQUEST` | 주행을 멈추고 파지 확인 대기 또는 그리퍼 요청 |
| `DEFEND` | 확보 보고 후 방어. 현재 기본 동작은 정지 유지 |
| `OPPONENT_CHALLENGE` | 안전거리를 유지하며 상대 방향으로 접근. 충돌·밀어내기 명령을 뜻하지 않음 |
| `OPPONENT_HOLD`, `CROWD_HOLD` | 상대가 가깝거나 공간이 좁아 대기 |
| `OWNERSHIP_CONFLICT` | 서로 모순되는 확보 보고로 정지 |
| `EDGE_ESCAPE`, `EDGE_STOP` | 경계 안쪽 방향으로 탈출 시도 또는 정지 |
| `SAFE_STOP` | 안전 입력 이상으로 정지 |

서로 다른 실험 제어기가 있으므로 같은 종류의 행동도 이름이 조금 다릅니다.

## 4. 그다음 실행할 수 있는 것

| 하고 싶은 일 | 명령 | 무엇을 확인하나 |
|---|---|---|
| 기본 전략 10개 시험 | `cd ../../mission2 && python3 test/scenarios.py` | 기본 Mission2Controller의 상태 전환 |
| BT 실험 8개 시험 | `python3 test/mission2_bt_scenarios.py` | BT 우선순위·Kalman·MPPI 조합의 합성 결과 |
| 임무 2 전체 단위 테스트 | `python3 -m pytest -q test/test_mission2*.py` | 전략·추적·설정·Review·런타임 메서드·새 알고리즘 회귀 검사 |
| MCTS 판단 한 번 | `python3 experiments/mission2_algorithm_lab.py mcts` | 합성 경기 상태에서 고른 전술과 탐색 횟수 |

작성 시점의 결과는 **기본 시나리오 10개·BT 시나리오 8개·임무 2 테스트 136개 통과**입니다. 단위 테스트는 로봇 영상이나 주행 창을 띄우지 않습니다.

## 5. Self-play 학습과 평가

우선 짧게 8회 학습합니다. 파일 이름은 아직 존재하지 않는 새 경로로 지정하세요.

```bash
python3 experiments/mission2_algorithm_lab.py train \
  --episodes 8 --output /tmp/mission2-policy-trial1.json
```

저장된 정책을 별도로 평가합니다.

```bash
python3 experiments/mission2_algorithm_lab.py evaluate \
  --policy /tmp/mission2-policy-trial1.json --episodes 8
```

| 출력 | 읽는 방법 |
|---|---|
| `episode`, `steps` | 학습 회차와 가상 환경의 진행 단계 |
| `return` | 설정한 보상의 합. 실제 승률과 다름 |
| `action`, `visits`, `values` | MCTS 선택 행동·행동별 탐색 횟수·모델상 추정 보상 |
| `wins`, `episodes` | 단순 환경에서 평가한 승리 횟수·평가 횟수 |

현재 직접 실행한 결과는 **0승/8회**입니다. 학습·저장·평가가 실행되는 것은 확인했지만 성능 향상은 입증하지 못했습니다. 이 정책은 실제 로봇에 자동 설치되지 않습니다.

설정은 [mission2_algorithm_lab.yaml](config/mission2_algorithm_lab.yaml)에 있습니다. 다른 설정을 시험하려면 `--config 설정파일경로`를 지정합니다. 경쟁형 PPO self-play 프로토타입이며 협력형 MAPPO 논문의 완전한 재현은 아닙니다.

## 6. 실제 로봇 시험과의 차이

| 지금 PC에서 검증하는 것 | 아직 별도 검증이 필요한 것 |
|---|---|
| 가상 입력에 대한 상태 전환 | 실제 카메라·LiDAR의 검출률과 지연 |
| 필터·탐색·학습 계산 | Pi에서의 처리시간과 발열 |
| 단순 환경에서 접근·보유·탈락 | 실제 파지 유지·큐브 유실·수직 들어올리기 확보 판정 |
| 코드상의 충돌·경계 검사 | 미끄러짐·밀림·접촉·제동거리·센서 사각 |

기존 ROS launch는 별도의 개발 시험용입니다. 새 Review·MCTS·학습 정책이 자동 연결되지 않습니다. 여기서 `PASS`가 나와도 실제 경기 동작이 검증됐다는 뜻은 아닙니다.

navigation 전체 테스트에는 임무 1도 포함됩니다. 이전 전체 실행에서 나온 복귀 시뮬레이션 실패 5개는 main에서도 재현됐으며, 위 임무 2 테스트 136개 결과와 구분해야 합니다.

## 7. 자주 막히는 부분

| 증상 | 확인할 것 |
|---|---|
| `can't open file ...` | 현재 위치가 `tests/Lidar/robot_navigation`인지와 파일이 있는 브랜치인지 확인 |
| `No module named numpy/yaml/pytest` | 현재 Python 환경에 NumPy·PyYAML·pytest가 설치돼 있는지 확인 |
| 화면에 로봇이 안 보임 | 정상. 위 명령은 터미널 출력 방식 |
| 정책 파일이 이미 있다고 나옴 | 새 출력 파일명을 사용. 기존 결과를 자동 덮어쓰지 않음 |
| `evaluate`에서 파일을 못 찾음 | 먼저 train을 실행하고 같은 `--output` 경로를 `--policy`에 사용 |

더 자세한 구조와 한계는 [알고리즘 설명](../../../docs/architecture/mission2_algorithm_lab.md), [Review 실험](../../../docs/architecture/mission2_review_experiment.md), [통합 검토 기록](../../../docs/architecture/mission2_integration_review_2026-11-01.md)을 참고하세요.
