# mission2

임무 2 경기에 쓰는 것을 한곳에 모은 ROS 2 패키지다. 노드, 판단 로직, 설정, launch, 시뮬레이션이 모두 여기 있다.

## 파일

| 위치 | 내용 | Pi로 보냄 |
|---|---|---|
| `mission2/node.py` | 경기 노드 `mission2_node`. 카메라 큐브·경계, LiDAR, 오도메트리, 그리퍼 서비스를 판단 로직에 연결한다 | 보냄 |
| `mission2/fsm.py` | 상태 전환 `Mission2Fsm` (RUSH, HOLD, ROAM, SCAN, APPROACH). 명령은 내지 않는다 | 보냄 |
| `mission2/behaviors.py` | 상태별 주행. RUSH·SCAN·HOLD 대기(RETURN·PARK)는 구현, HOLD 탈출(ESCAPE)·ROAM은 자율주행 담당 코드가 들어갈 자리(임시 동작) | 보냄 |
| `mission2/tracker.py` | 상대 추적 `OpponentTracker` (등속 Kalman, 오도메트리 위치·속도). `~/opponents` 토픽으로 결과를 낸다 | 보냄 |
| `mission2/controller.py` | 안전 규칙 `override()` (SAFE_STOP > EDGE_ESCAPE > AVOID)와 주행 도우미. 예전 단일 판단 로직 `step()`도 남아 있다 | 보냄 |
| `mission2/field.py` | LiDAR 점으로 경기장 벽을 맞춰 탈락선 4개와 벽이 아닌 물체(상대)의 가장 가까운 점·중심을 추정 | 보냄 |
| `config/mission2.yaml` | 노드·판단 로직 파라미터. 현장 조정값은 여기에 둔다 | 보냄 |
| `config/mission2_approach.yaml` | 임무 1 큐브 접근(`cube_perception/config/approach.yaml`) 위에 덮어쓰는 임무 2 값 | 보냄 |
| `config/gripper_mission2.yaml` | 그리퍼(`cube_perception/config/gripper.yaml`) 위에 덮어쓰는 임무 2 값 | 보냄 |
| `mission2/starter.py` | 출발 대기 노드 `mission2_starter`. go 신호(FIFO)를 받자마자 `mission2_node`를 켠다 | 보냄 |
| `mission2/capture_guard.py` | 그리퍼 고장 처리 (경기를 멈추지 않고 빈손 집기처럼 다룸) | 보냄 |
| `launch/mission2.launch.py` | 모터·LiDAR + 카메라·큐브 인식 + `mission2_node` + 그리퍼 + twist_mux + 출발 대기 + 경기 기록 | 보냄 |
| `scripts/` | `mission2.sh`(노트북: ready·go·stop·fetch), `pi_mission2.sh`(Pi: 전체 실행), 설명 [scripts/README.md](scripts/README.md) | 보냄 |
| `test/` | 단위 테스트, 시나리오(`scenarios.py`), 회피 시뮬레이션 창(`avoid_sim.py`) | 보내지 않음 |

카메라·큐브 접근·그리퍼는 옆 폴더 `cube_perception`, 모터·LiDAR 실행은 `robot_navigation`에 있고 이 패키지가 가져다 쓴다. 구성은 [../README.md](../README.md)를 본다.

## Pi에 올리기와 실행

```bash
src/mission2/deploy_to_pi.sh pi@<Pi IP>     # 노트북에서. Pi의 ~/mission2_ws로 보낸다
```

경기 실행(ready → go → stop)과 경기 기록은 [scripts/README.md](scripts/README.md)를 본다.

```bash
cd src/mission2/mission2/scripts
./mission2.sh ready pi@<Pi IP>    # 띄우고 출발 준비까지 기다림
./mission2.sh go                  # 출발 (이후 PC logout)
./mission2.sh stop                # 연습 뒤 정지
./mission2.sh fetch               # 경기 기록 가져오기
```

서보 없이 시험하려면 `./mission2.sh ready gripper_hardware:=false`.

## 노트북에서 시험

빌드 없이 실행된다 (`conftest.py`가 import 경로를 넣는다).

```bash
cd src/mission2/mission2
python3 -m pytest -q test
python3 test/scenarios.py                                  # 합성 입력 시나리오 10개
python3 test/avoid_sim.py --scenario one_chase --runs 2    # 회피 시뮬레이션 창
```
