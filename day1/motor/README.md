# 모터 확인 이력과 재현용 시험

기록일: 2026-10-22

사용자가 좌우 기본 시험·직진 성공, Pi–OpenCR ROS 통신·센서 토픽 수신을 확인했다. 노드 `/turtlebot3_node`, `/diff_drive_controller`, `/cmd_vel` 타입 `geometry_msgs/msg/TwistStamped`. 확인 기하값 wheels.separation=0.160 m, wheels.radius=0.033 m. 배터리 연결 약 11.49 V·torque=true, USB 로직 전원만 연결 약 0.05~0.07 V·torque=false. Pi 전원과 OpenCR·모터 구동 전원을 구분한다.

직진 후 odom x 약 0.333 m 출력은 실제 거리 비교·보정 완료를 의미하지 않는다. 최종 펌웨어 모델과 실제 기하 설정 일치는 미확인이다.

안내했던 드라이버 명령(이번 작업에서 실행하지 않음):

```bash
source /opt/ros/jazzy/setup.bash
ros2 run turtlebot3_node turtlebot3_ros \
  -i /dev/ttyACM0 --ros-args \
  --params-file "$(ros2 pkg prefix --share turtlebot3_bringup)/param/burger.yaml" \
  -p 'namespace:=""'
```

namespace 초기화 생략 시 과거 예외가 있었다. burger.yaml 사용이 최종 펌웨어 burger 확정을 뜻하지 않는다.

```bash
python3 day1/motor/test_sequence.py
# 실물 주변 확보·전원·모델·토픽 타입 확인 후에만:
python3 day1/motor/test_sequence.py --execute
```

기본은 ROS import 없이 계획만 출력한다. `config.json`에 토픽·속도·시간·20 Hz·연결 제한 시간을 분리했다. 시작 정지 3초, 직진/반시계/후진/시계 각 5초, 사이 정지 1초다. 매 메시지 현재 stamp를 사용하며 정상·Ctrl+C·예외 시 finally에서 정지를 반복 전송한다. 전원 단절·프로세스 강제 종료·통신 장애에서는 정지 전달을 보장할 수 없으므로 사람이 즉시 전원을 차단할 수 있어야 한다. 다른 cmd_vel 발행자는 중지한 상태에서 시험한다.

이 순서는 원위치 복귀 경로가 아니다. 자동 합격 판정은 없다. **새 종합 코드의 실제 로봇 실행 결과는 미확인**이다.
