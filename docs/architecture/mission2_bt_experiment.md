# 임무 2 BT/Kalman/MPPI 실험 코드

이 문서는 독립 실험 [mission2_bt_experiment.py](../../tests/Lidar/robot_navigation/robot_navigation/mission2_bt_experiment.py)와 새 ROS 어댑터 [mission2_bt_experiment_node.py](../../tests/camera/cube_perception/mission2_bt_experiment_node.py)를 설명한다. 임무 1 `grid_nav.py`/`drive_node.py`는 수정하거나 실행하지 않는다. 기존 mission2_node와도 별도 launch/entrypoint다. 이 실험에는 기본 잠금이 있는 ROS 실행 경로가 있지만, 현재 파라미터가 검증되었거나 실제 주행 승인을 받은 것은 아니다.

## 구성

- **우선순위 Behavior Tree:** `DisabledOrFinished → SensorGuard → BoundaryEscape → OwnershipGuard → OpponentCarrierAction → FreshCubeAction → SearchAction`. 첫 적용 규칙이 해당 tick의 명령을 소유한다.
- **상대 Kalman 추적:** 새 `mission2_lidar_opponents.py`가 기존 2D LiDAR 스캔에서 작은 compact cluster 후보를 찾고, scan 간 최근접 연관으로 실험용 ID와 odom 위치·속도를 만든다. 벽처럼 긴 cluster와 우리 차체 근처는 거르지만, 상대 로봇 분류 전용 detector가 아니어서 오검출/누락이 가능하다.
- **큐브 보유 판정 지연:** 상대 cluster가 카메라에서 검출한 큐브와 가까우며 여러 scan에 걸쳐 함께 움직일 때만 `has_cube=True` 후보를 낸다. 근접/겹침만으로는 판정하지 않는다. 증거가 약하거나 오래되면 Unknown으로 둔다. 여전히 heuristic이며 실제 파지 확인은 아니다.
- **제한된 MPPI:** 작은 표본·짧은 horizon으로 differential-drive 명령을 샘플링하고 장애물 섹터, 경계, 예측 상대 위치에 닿는 rollout은 버린다. 남은 rollout의 앞 제어를 비용 기반 가중 평균한다. 공격을 위해 로봇과 접촉하는 명령은 허용하지 않고 rival carrier에는 standoff 목표만 준다.

## 테스트

```bash
cd tests/Lidar/robot_navigation
python3 -m pytest -q test/test_mission2_bt_experiment.py
python3 -m pytest -q test/test_mission2_bt_experiment.py
(cd ../../mission2 && python3 -m pytest -q test/test_controller.py test/test_scenarios.py)
```

테스트는 합성 LiDAR 점군/센서 스냅샷을 사용한다. 결과는 cluster 추출·ID 유지·co-motion gate·상태 전이·필터 예측·속도 범위·안전 정지를 검증하며 Gazebo 물리, 실제 4로봇 검출률, ROS 통합 또는 실기 안전성을 증명하지 않는다.

## 연결 전제 / 주의

1. LiDAR cluster heuristic은 YOLO 없이 현재 센서로 만든 초기 시도다. 로봇 외형/바퀴/그리퍼, 바닥 반사, 다른 장애물, 서로 접촉한 로봇이 cluster 형상에 미치는 영향을 실기 녹화로 측정해야 한다.
2. 큐브와 상대 cluster의 co-motion은 후보 증거일 뿐 물리적 결합을 보증하지 않는다. `has_cube=True`를 공격적 행동에 쓰기 전에 여러 각도·가림·정지·드롭 상황에서 오탐률/미탐률을 평가해야 한다.
3. boundary 추정은 frame·시간·신뢰도를 보장해야 한다. 누락은 안전 정지로 취급한다.
4. 8방향 LiDAR 섹터는 거친 충돌 비용용이다. MPPI는 footprint/센서 오차를 완전 모델링하지 않으며, 설정은 경기장 모형과 hardware-in-the-loop에서 검증하기 전 실기 구동에 사용하지 않는다.
5. 이 코드는 비교 실험의 기반이다. 새 ROS 어댑터는 선택적으로 이 controller와 LiDAR cluster tracker를 실행하지만, 기존 Mission 2 runtime 및 Mission 1은 별도이며 변경하지 않았다.
