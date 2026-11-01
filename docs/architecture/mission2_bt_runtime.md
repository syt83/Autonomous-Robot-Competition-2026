# 임무 2 BT/Kalman/MPPI 런타임 실험 어댑터

기존 임무 1 `drive_node`, `grid_nav`, 기존 임무 2 `mission2_node`는 수정하지 않는다. 새 ROS 어댑터는 `tests/camera/cube_perception/mission2_bt_experiment_node.py`이며 전략 코어는 `tests/Lidar/robot_navigation/robot_navigation/mission2_bt_experiment.py`다. 상대 탐지는 추가한 `mission2_lidar_opponents.py`가 기존 2D LiDAR scan에서 작은 compact cluster 후보를 찾는다. `mission2_bt_experiment.launch.py`는 drive_node를 끈 상태로 모터·LiDAR, 카메라 큐브 노드, 그리퍼, twist_mux, 실험 노드를 따로 띄운다.

## 안전 잠금

- 기본 설정은 `allow_motion: false`, `start_enabled: false`다. false인 동안 주기적으로 0 속도만 보낸다.
- launch 때 `allow_motion:=true`를 명시해 잠금을 풀어도, `/mission2_bt_experiment_node/enable` SetBool true 서비스 호출 전에는 움직이지 않는다.
- 활성화 요청은 신선한 LiDAR, odometry, 노란 경계 입력 및 그리퍼 open 서비스 확인을 요구한다.
- 주행 중 필수 센서가 누락·stale이 되면 정지 명령을 계속 발행한다. 컨트롤러 오류, 유한하지 않은 속도, 그리퍼 서비스 타임아웃/오류, 파지 재시도 제한 초과 시 fault를 latch해 비활성화한다. 다시 시작하려면 작업자가 false 정지 후 원인 확인 및 재활성화해야 한다.
- 속도는 YAML의 mission 상한과 MPPI 상한 중 작은 값으로 제한한다. 모터 watchdog / twist_mux timeout은 별도의 마지막 방어선이며 실제 설정을 확인해야 한다.

## 상대 추적의 한계

- 무거운 YOLO는 사용하지 않는다. LiDAR 인접 빔을 compact cluster로 묶고 크기·직선성·차체 영역 heuristic으로 벽과 우리 차체를 일부 제외한다. 이 방식은 다른 작은 장애물을 상대 로봇으로 오검출하거나, 가까이 붙은 상대를 하나로 합칠 수 있다.
- stable ID 연관과 간단한 속도 smoothing으로 세 상대 후보를 추적한다. 센서 범위 밖/가림/교차 때 ID가 바뀔 수 있다.
- 상대가 큐브를 가진 증거는 카메라 큐브 위치와 LiDAR cluster가 여러 scan에 걸쳐 함께 움직이는지로 만든 heuristic이다. 물체가 단지 옆에 놓였거나 좌표 오차가 있으면 잘못 분류될 수 있다. 확인되지 않은 보유 여부는 `UNKNOWN`으로 유지한다.
- 이 detector는 아직 실기 오검출률·누락률을 측정하지 않았다. 경합 상황에서 상대에게 돌진하거나 밀도록 명령하지 않는다. 검증 전에 ownership 보고를 전략 근거로 신뢰해서는 안 된다.

처음에는 **실제 구동부 전원을 끄거나 바퀴를 지면에서 띄워서** 토픽·서비스·방향·0속도·stop 동작만 확인한다. allow_motion을 켜는 것은 주변을 비운 시험장에서 비상 정지 담당자를 배치하고 확인한 다음에만 한다. 이 코드는 경기 사용 승인을 뜻하지 않는다.

## 실행 인터페이스

설치된 ROS workspace를 source한 상태에서:

```bash
ros2 launch cube_perception mission2_bt_experiment.launch.py gripper_hardware:=false
ros2 service call /mission2_bt_experiment_node/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /mission2_bt_experiment_node/enable std_srvs/srv/SetBool "{data: false}"
```

첫 명령은 기본 `allow_motion:=false`라 모터 명령은 계속 0이다. 바퀴를 띄운 제어 흐름 점검 후, 별도 시험에서만 `allow_motion:=true`를 지정한다. 시작 후 언제든 enable false로 정지할 수 있다. 새 launch는 임무 1 `drive_node`를 실행하지 않는다.

상대 detector는 별도 ROS topic을 요구하지 않고 scan을 직접 받아 heuristic tracks를 BT/Kalman에 전달한다. D435i HSV 큐브 detector 및 노란 경계 추정은 기존 토픽을 사용한다. 노란 경계점 추정도 조명·가림 조건에서 검증되지 않았다.

## 시험

ROS 비의존 로직과 입력 스키마 테스트:

```bash
cd tests/Lidar/robot_navigation
python3 -m pytest -q test/test_mission2_lidar_opponents.py test/test_mission2_bt_experiment.py test/test_mission2_bt_runtime_contract.py
python3 test/mission2_bt_scenarios.py
```

이들은 합성 입력 테스트이지 Gazebo 물리, 상대 검출 정확도, ROS graph, 실제 모터/그리퍼 안전성 검증이 아니다. 실제 주행 전에는 wheels-up ROS integration, sensor-dropout/fault injection, 바닥 경계 정지거리, 비상정지, 그리퍼 capture/release 검증이 필요하다.
