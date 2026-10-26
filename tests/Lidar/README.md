# Lidar 센서 launch 파일 (테스트용)

YDLIDAR X4 Pro 라이다를 중심으로, 카메라·센서 TF·속도 명령 중재기까지 함께 띄우는 ROS 2 (Jazzy) launch 파일 모음입니다.
나중에 `robot_bringup` 패키지의 `launch/`로 옮기기 전에 내용을 검토하려고 `tests/Lidar/`에 모아 두었습니다.

## 파일 구성

```
tests/Lidar/
├── README.md               # 이 문서
├── launch/
│   ├── lidar.launch.py     # YDLIDAR X4 Pro 드라이버
│   ├── camera.launch.py    # RealSense D435i 컬러 스트림
│   ├── sensors.launch.py   # 라이다 + 카메라 + 센서 장착 TF 통합 실행
│   └── twist_mux.launch.py # /cmd_vel 중재기
└── robot_navigation/       # LiDAR 반응형 주행 노드 (ROS 2 패키지, 실기 시험 전)
```

`robot_navigation`의 동작과 실행 방법은 [robot_navigation/README.md](robot_navigation/README.md)를 봅니다. 실기 시험을 통과하면 `src/`로 옮깁니다.

## 각 파일 설명

### `lidar.launch.py`

- `ydlidar_ros2_driver` 패키지의 `ydlidar_ros2_driver_node`를 실행합니다.
- 기본 파라미터 파일: `robot_bringup/config/ydlidar_x4_pro.yaml`
- launch 인자

  | 인자 | 기본값 | 설명 |
  |------|--------|------|
  | `params_file` | `.../config/ydlidar_x4_pro.yaml` | 드라이버 파라미터 파일 |
  | `port` | `/dev/ttyUSB0` | 라이다 시리얼 포트 (파라미터 파일 값보다 우선) |

- 출력: `/scan` (`sensor_msgs/LaserScan`), frame은 파라미터 파일의 `frame_id`(`laser_frame`)

```bash
ros2 launch robot_bringup lidar.launch.py
ros2 launch robot_bringup lidar.launch.py port:=/dev/ttyUSB1
```

### `camera.launch.py`

- `realsense2_camera` 패키지의 `realsense2_camera_node`를 노드 이름 `camera`로 실행합니다.
- 기본 파라미터 파일: `robot_bringup/config/realsense_color.yaml`
- 출력: `/camera/color/image_raw`, `/camera/color/camera_info`
- TODO(A): `cube_detector`를 C++ 컴포저블 노드로 옮기면 `ComposableNodeContainer`로 바꿔 이미지 복사 없이 넘길 예정입니다.

### `sensors.launch.py`

- `lidar.launch.py`와 `camera.launch.py`를 포함(include)하고, 센서 장착 위치를 static TF로 발행합니다.
  - `base_link -> laser_frame` (x, y, z, yaw)
  - `base_link -> camera_link` (x, y, z, pitch, ROS 규약상 +pitch는 정면이 아래를 향함)
- 장착 위치는 `robot_bringup/config/sensor_mounts.yaml`에서 읽습니다. 마운트가 확정되면 C가 갱신합니다.
- launch 인자: `use_lidar`(기본 `true`), `use_camera`(기본 `true`)

```bash
ros2 launch robot_bringup sensors.launch.py
ros2 launch robot_bringup sensors.launch.py use_camera:=false   # 라이다만
```

`sensor_mounts.yaml`에 필요한 키:

```yaml
lidar:
  x: 0.0        # m
  y: 0.0
  z: 0.0
  yaw_deg: 0.0
camera:
  x: 0.0
  y: 0.0
  z: 0.0
  pitch_deg: 0.0
```

### `twist_mux.launch.py`

- `twist_mux`로 여러 속도 명령을 우선순위에 따라 하나로 합칩니다. (공용 파일, 팀 검토 필요)
  - 입력: `/cmd_vel_nav` (B 주행 노드), `/cmd_vel_grasp` (grasp_sequencer)
  - 출력: `/cmd_vel` (`cmd_vel_out`을 리매핑)
- 파라미터 파일: `robot_bringup/config/twist_mux.yaml`
- 주의: Jazzy의 `twist_mux`와 TurtleBot3 노드가 `Twist`/`TwistStamped` 중 무엇을 쓰는지 팀에서 맞춰야 합니다. 타입이 다르면 로봇이 움직이지 않습니다. `ros2 topic info /cmd_vel -v`로 확인하세요.

## 실행 전 준비 사항 (현재 저장소에 없는 것)

이 launch 파일들은 모두 `get_package_share_directory('robot_bringup')`로 경로를 찾기 때문에, 지금 위치(`tests/Lidar/`)에서는 바로 실행되지 않습니다. 실행하려면 아래가 필요합니다.

1. `robot_bringup` 패키지 (`src/` 아래에 만들고 `launch/`, `config/`를 share로 설치)
2. 설정 파일 4개 (`robot_bringup/config/`)
   - `ydlidar_x4_pro.yaml` — [day1/lidar/X4-Pro.yaml](../../day1/lidar/X4-Pro.yaml)을 바탕으로 작성 가능 (Pi 원본 대조 대기 중)
   - `realsense_color.yaml`
   - `sensor_mounts.yaml`
   - `twist_mux.yaml`
3. 외부 ROS 패키지: `ydlidar_ros2_driver`(소스 빌드), `realsense2_camera`, `twist_mux`

현장에서 바꿔야 하는 값(포트, 장착 위치, 속도 우선순위 등)은 코드가 아니라 위 설정 파일에서 조정합니다.

## 확인 방법

```bash
# 라이다 단독
ros2 launch robot_bringup lidar.launch.py
ros2 topic hz /scan          # 약 10 Hz (frequency: 10.0)

# 센서 통합 + TF
ros2 launch robot_bringup sensors.launch.py
ros2 run tf2_ros tf2_echo base_link laser_frame
```
