# YDLIDAR X4 Pro

기록일: 2026-10-22. 친구 담당의 기존 코드는 변경하지 않았다.

사용자 확인 이력: Pi `~/ros2_ws/src/ydlidar_ros2_driver`, SDK 1.2.20, ROS driver 1.0.1. `Lidar has started` 로그와 `/scan` 거리 데이터 수신 성공. 시작 시 baseplate 정보 조회 실패와 checksum 오류가 있었다. 장시간 안정성·방향·정확도 보정은 미확인이다.

`X4-Pro.yaml`은 **대화 출력에서 재작성, Pi 원본 대조 대기** 상태다. 기존 드라이버를 덮어쓰지 않는다. 재연결 후 포트 번호를 확인한다. Pi에서 기존 workspace를 source한 뒤 사용할 재현 명령:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node \
  --ros-args --params-file <X4-Pro.yaml의 절대경로>
```

위 경로 자리표시는 실제 경로로 바꾼다. 이번에는 실행하지 않았다.
