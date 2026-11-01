# 2026-11-01 임무 2 LiDAR 상대 추적 실험 기록

## 작업 내용

- YOLO 추가 없이 현재 YDLIDAR X4 Pro의 2D scan을 사용해 작고 compact한 상대 로봇 후보 cluster를 찾는 실험기를 추가했다.
- 긴 선형 cluster와 근거리 자체 차체 영역을 휴리스틱으로 제외하고, world/odom 좌표에서 scan 간 cluster를 연결해 임시 ID와 속도를 추정한다.
- 기존 카메라 큐브 추정치와 LiDAR cluster가 여러 scan에 걸쳐 함께 움직일 때만 큐브 운반 후보로 표시한다. 단순 근접은 소유 증거로 쓰지 않는다.
- 새 detector를 독립 Mission 2 BT/Kalman/MPPI 실험 ROS 노드에 연결했다. 기본 주행 잠금은 유지된다.
- 별도 LiDAR cluster 단위 테스트를 추가했다.

## 검증

- `test/test_mission2_lidar_opponents.py`를 포함한 Mission 2 관련 테스트: 71개 통과
- camera/perception 테스트: 50개 통과
- Python compile, Pylance 진단, `git diff --check`: 통과
- Mission 1 경로·설정 파일은 수정하지 않았다.

## 한계와 주의

이 코드는 **상대 검출용 학습 모델이 아니라 실험용 LiDAR 형상 휴리스틱**이다. 작은 장애물 오검출, 서로 붙은 로봇 병합, 시야 가림, track ID 교환이 가능하다. 큐브와 상대 cluster의 co-motion도 실제 그리퍼 파지를 증명하지 않는다. Gazebo 또는 실물 경쟁 로봇 주행 검증은 하지 않았다. `allow_motion` 기본값은 false이며, wheel-off-ground 점검과 저속 모형 시험 전에는 이동 잠금을 풀지 않는다.
