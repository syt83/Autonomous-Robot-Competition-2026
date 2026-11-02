# mission2

임무 2 경기에 쓰는 것을 한곳에 모은 ROS 2 패키지다. 노드, 판단 로직, 설정, launch, 시뮬레이션이 모두 여기 있다.

## 파일

| 위치 | 내용 | Pi로 보냄 |
|---|---|---|
| `mission2/node.py` | 경기 노드 `mission2_node`. 카메라 큐브·경계, LiDAR, 오도메트리, 그리퍼 서비스를 판단 로직에 연결한다 | 보냄 |
| `mission2/controller.py` | ROS 없는 판단 로직 `Mission2Controller` (가장자리 탈출, 상대 회피, 큐브 접근, 확보 후 수비) | 보냄 |
| `mission2/field.py` | LiDAR 점으로 경기장 벽을 맞춰 탈락선 4개와 벽이 아닌 물체(상대)를 추정 | 보냄 |
| `config/mission2.yaml` | 노드·판단 로직 파라미터. 현장 조정값은 여기에 둔다 | 보냄 |
| `config/mission2_approach.yaml` | 임무 1 큐브 접근(`cube_perception/config/approach.yaml`) 위에 덮어쓰는 임무 2 값 | 보냄 |
| `config/gripper_mission2.yaml` | 그리퍼(`cube_perception/config/gripper.yaml`) 위에 덮어쓰는 임무 2 값 | 보냄 |
| `launch/mission2.launch.py` | 모터·LiDAR + 카메라·큐브 인식 + `mission2_node` + 그리퍼 + twist_mux | 보냄 |
| `test/` | 단위 테스트, 시나리오(`scenarios.py`), 회피 시뮬레이션 창(`avoid_sim.py`) | 보내지 않음 |

카메라·큐브 접근·그리퍼 노드는 `cube_perception`(tests/camera), 모터·LiDAR 실행은 `robot_navigation`(tests/Lidar/robot_navigation)에 그대로 있고 이 패키지가 가져다 쓴다.
BT·MCTS·Review 같은 임무 2 실험 코드는 `robot_navigation`에 남아 있다([README_MISSION2.md](../Lidar/robot_navigation/README_MISSION2.md)). 실험 코드도 `mission2.controller`를 쓴다.

## Pi에 올리기와 실행

```bash
tests/camera/scripts/deploy_to_pi.sh pi@<Pi IP>     # 노트북에서. mission2도 함께 복사·빌드한다
```

```bash
# Pi에서
ros2 launch mission2 mission2.launch.py
ros2 service call /mission2_node/enable std_srvs/srv/SetBool "{data: true}"
```

서보 없이 시험하려면 `gripper_hardware:=false`를 붙인다.

## 노트북에서 시험

빌드 없이 실행된다 (`conftest.py`가 import 경로를 넣는다).

```bash
cd tests/mission2
python3 -m pytest -q test
python3 test/scenarios.py                                  # 합성 입력 시나리오 10개
python3 test/avoid_sim.py --scenario one_chase --runs 2    # 회피 시뮬레이션 창
```
