# cube_perception (A. 인지)

빨간 큐브를 찾아 `/perception/cube`(`robot_interfaces/msg/Cube`)로 발행하는 ROS 2 패키지입니다. 경기에서는 **Pi 안에서만** 돕니다. 대회 규정상 시작 후 외부 통신이 금지되므로 노트북은 경기 중에 쓰지 않습니다.

```
D435i ─▶ realsense2_camera ─▶ /camera/camera/color/image_raw ─▶ cube_node ─▶ /perception/cube ─▶ 주행 노드(B)
```

**아직 `tests/`에 둡니다.** Pi와 로봇에서 확인이 끝나면 `src/`로 옮깁니다. 이 폴더 자체가 colcon 패키지(`package.xml`, `setup.py`)입니다.

## 폴더 구성

| 경로 | 내용 | Pi로 보내나 |
|---|---|---|
| `cube_detector/` | ROS에 의존하지 않는 검출 코어 (HSV 검출, 거리 계산, 검증 게이트, 시간 필터) | 보냄 |
| `cube_perception/cube_node.py` | ROS 2 노드: `/perception/cube` 발행 | 보냄 |
| `cube_perception/approach.py`, `approach_node.py` | 큐브 접근 경로 생성 (ROS 없는 규칙 + ROS 노드) | 보냄 |
| `config/` | `hsv.yaml`(검출), `camera.yaml`(카메라·장착), `gate.yaml`(게이트·필터). 현장 조정값은 여기에만 둔다 | 보냄 |
| `launch/cube.launch.py` | 카메라 드라이버 + `cube_node` | 보냄 |
| `launch/mission_test.launch.py` | 모터·라이다·주행 노드(B) + 카메라 + 큐브 접근 + twist_mux | 보냄 |
| `scripts/` | `deploy_to_pi.sh`(노트북 → Pi 복사·빌드), `pi_cube.sh`(Pi에서 실행) | 보냄 |
| `test/` | 단위 테스트 (`python3 -m pytest tests/camera -q`) | 보냄 |
| `tools/` | 노트북 전용 도구 (촬영, 평가, 캘리브레이션, 실시간 확인) | 보내지 않음 |

메시지 정의는 [`tests/interfaces/robot_interfaces`](../interfaces/robot_interfaces)에 있습니다. 근거와 측정 결과는 [데이터셋 문서](../../docs/guides/camera/dataset-and-results.md)에 있습니다.

## Pi에 올리고 실행하기

1. D435i를 Pi의 **파란색 USB 3 포트**에 꽂습니다.
2. 노트북에서 (Pi와 같은 네트워크):
   ```bash
   tests/camera/scripts/deploy_to_pi.sh pi@<Pi IP>
   ```
3. Pi에서:
   ```bash
   ~/nav_ws/src/cube_perception/scripts/pi_cube.sh
   ```
4. 확인 (Pi의 다른 터미널):
   ```bash
   export ROS_DOMAIN_ID=30 && source /opt/ros/jazzy/setup.bash && source ~/nav_ws/install/setup.bash
   ros2 topic echo /perception/cube
   ```

`cube_node`는 5초마다 `fps, 처리 ms, 캡처~발행 ms`를 로그로 남깁니다. `ROS_DOMAIN_ID`는 주행 노드와 같은 30을 씁니다.

## cube_node가 하는 일

- 카메라 프레임마다 한 번 발행합니다. 큐브가 없어도 `state=NONE`으로 발행하므로, 발행이 끊기면 카메라나 노드가 멈춘 것입니다.
- `header.stamp`는 카메라 캡처 시각입니다. 좌표는 `base_link` 기준 X 전방, Y 좌측(m)이고 방위각은 왼쪽이 +입니다.
- 시작하면 카메라 드라이버의 적외선 프로젝터를 끄고 자동 노출·화이트밸런스 설정을 넣습니다. 드라이버 launch의 `config_file`로는 이 값이 적용되지 않아서입니다.

## 노트북에서 시험하기

```bash
mkdir -p ~/cube_ws/src && ln -s ~/robot_ws/tests/camera ~/cube_ws/src/cube_perception \
  && ln -s ~/robot_ws/tests/interfaces/robot_interfaces ~/cube_ws/src/robot_interfaces
cd ~/cube_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
source install/setup.bash && ros2 launch cube_perception cube.launch.py
```

## 큐브 접근 + LiDAR 주행 같이 시험하기

```
/scan, /odom ─▶ drive_node (B, 벽 따라가기) ─▶ cmd_vel_nav ──────┐
/perception/cube, /scan, /odom ─▶ approach_node ─▶ cmd_vel_approach ─┤ twist_mux ─▶ /cmd_vel
                                                                     └ approach(50) > navigation(10)
```

| 단계 | 동작 |
|---|---|
| SEARCH | 아무것도 내보내지 않는다. 주행 노드가 벽을 따라 탐색한다 |
| ALIGN | 큐브가 1.2 m 안에 확정되면 제어를 넘겨받아 제자리에서 방향을 맞춘다 |
| APPROACH | 큐브를 지나는 원호로 간다. 0.6 m 안에서는 0.08 m/s |
| CREEP | 큐브가 0.25 m 안으로 들어와 카메라 아래로 빠지면 오도메트리로 0.20 m 곧게 서행 |
| CAPTURED | 정지하고 `/drive_node/return_home`을 불러 주행 노드가 출발 위치로 복귀하게 한다 |

- 큐브 위치는 확정될 때마다 오도메트리 좌표로 저장한다. 카메라가 잠깐 놓치거나 가까이서 화면 밖으로 나가도 계속 간다.
- LiDAR는 큐브(50 mm)를 보지 못하므로, 큐브까지 가는 길에 LiDAR 점이 있으면 벽·장애물로 보고 접근을 그만둔다. 3초 동안 주행 노드에 맡긴 뒤 다시 시도한다.
- 주행 노드(B) 파일은 고치지 않았다. B가 열어 둔 `~/return_home` 서비스를 쓴다.
- **아직 그리퍼를 닫지 않는다.** 서보·ToF·스위치(`gripper_io`)가 생기면 CREEP·CAPTURED에서 쓴다.

Pi에서 (`deploy_to_pi.sh`로 올린 뒤):

```bash
~/nav_ws/src/cube_perception/scripts/pi_mission_test.sh     # 실행. 출발 신호 전에는 움직이지 않는다
~/nav_ws/src/cube_perception/scripts/mission_start.sh       # 다른 터미널에서 출발
~/nav_ws/src/cube_perception/scripts/mission_stop.sh        # 정지
```

모터 포트는 `/dev/serial/by-id/`의 OpenCR 경로를 기본으로 쓴다. `ttyACM0`/`ttyACM1` 번호는 꽂는 순서에 따라 바뀐다.

설정은 `config/approach.yaml`, `config/twist_mux.yaml`이다. LiDAR 각도 값(`scan_yaw_deg` 등)은 주행 노드의 `drive.yaml`과 같아야 한다.
