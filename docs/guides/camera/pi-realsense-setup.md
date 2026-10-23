# Pi RealSense D435i 드라이버 설치와 검증

로봇의 Raspberry Pi 5(Ubuntu 24.04, arm64)에서 RealSense D435i 컬러 영상을 ROS 2 Jazzy로 받기 위한 설치 절차와 검증 체크리스트이다. 노트북에 설치한 드라이버는 Pi에서 쓸 수 없으므로 Pi에도 따로 설치해야 한다. 노트북 개발 흐름은 [노트북 개발 → Pi 반영 가이드](../laptop-to-pi-workflow.md)를 따른다.

## 현재 상태

| 환경 | 상태 |
|---|---|
| 노트북 (x86_64, Ubuntu 24.04, ROS 2 Jazzy) | 확인됨. 아래 절차로 컬러 640×480 @30 fps 수신 (실측 약 27 fps) |
| Pi 5 (arm64, Ubuntu 24.04, ROS 2 Jazzy) | **apt 설치와 컬러 영상 수신 성공 (2026-10-22 하드웨어 담당자 확인 이력)**. 컬러 640×480 약 30 fps. 아래 "Pi 검증 기록" 참고. 원본 로그와 이 문서 기준 재측정은 아직 없다 |

Pi 실행·측정 스크립트는 [`day1/camera/`](../../../day1/camera/README.md)에 있다. 이 문서의 절차를 Pi에서 다시 실행하면 "Pi 검증 기록"을 갱신한다. [아키텍처 문서](../../architecture/README.md)의 미결정 사항에는 Hailo 검증과 같은 1주차 항목으로 올라 있다.

## 1. 준비

- Pi의 **USB 3.0 포트(파란색)**에 D435i를 연결한다. USB 2.0에서는 지원 해상도와 프레임레이트가 제한될 수 있다.
- 전원은 BOM의 5V/5A 강압 컨버터를 쓴다. D435i가 전류를 소비하므로 카메라 연결 후 전압 강하나 재부팅이 없는지 확인한다.
- Pi에 ROS 2 Jazzy가 설치되어 있어야 한다.

## 2. 설치

### 2.1 apt 패키지 (우선 시도)

```
sudo apt update
sudo apt install -y ros-jazzy-realsense2-camera ros-jazzy-realsense2-description
```

노트북과 Pi 모두에서 위 패키지가 설치되었다(`realsense2-camera` 4.58.4, `librealsense2` 2.58.4). Pi(arm64)에서도 apt 설치가 성공했다는 하드웨어 담당자의 확인 이력이 있다. 패키지를 찾지 못하는 환경이면 2.2로 넘어간다.

### 2.2 소스 빌드 (apt에 없을 때)

librealsense를 소스에서 빌드한 뒤 `realsense-ros`를 colcon으로 빌드한다. 커널 모듈 패치 없이 동작하는 RSUSB 백엔드로 빌드하는 방법을 우선 검토한다. 세부 절차는 librealsense와 realsense-ros 공식 문서를 따르고, 실제로 사용한 명령과 버전은 아래 "Pi 검증 기록"에 남긴다. 빌드 시간이 길 수 있으므로 일정에 여유가 있을 때 시도한다.

### 2.3 기기 인식 확인

```
lsusb | grep -i realsense
```

`Intel Corp. Intel(R) RealSense(TM) Depth Camera 435i` 줄이 보이면 USB 인식은 정상이다. 권한 문제로 열리지 않으면 udev 규칙과 사용자 그룹을 확인한다.

## 3. 실행

컬러 스트림만 사용한다. 깊이, 적외선, IMU는 끈다.

```
ros2 launch realsense2_camera rs_launch.py \
  camera_name:=camera \
  enable_depth:=false enable_infra1:=false enable_infra2:=false \
  enable_gyro:=false enable_accel:=false \
  rgb_camera.color_profile:=640x480x30
```

Pi에서 실제로 사용한 실행 스크립트는 `day1/camera/launch_color.sh`이다.

노드가 뜬 뒤에는 아래 파라미터를 **런타임에 직접 적용**한다 (`day1/camera/apply_runtime.sh`).

```
ros2 param set /camera/camera depth_module.emitter_enabled 0
ros2 param set /camera/camera rgb_camera.enable_auto_white_balance false
ros2 param set /camera/camera rgb_camera.enable_auto_exposure false
```

- `depth_module.emitter_enabled 0`은 적외선 프로젝터를 끈다. 이 파라미터의 기본값은 1(켜짐)이다. 깊이 스트림을 꺼도 프로젝터가 실제로 동작하는지는 독립적으로 확인하지 못했으므로 명시적으로 끈다. 상대 센서 방해 금지 규정과 관련된 항목이다.
- 자동 노출과 자동 화이트밸런스는 끄고 값을 고정하는 것이 설계 방침이다. 고정할 노출·게인·화이트밸런스 값은 경기장 조명에서 측정해 정한다. 이 값은 아직 정하지 않았다.
- **정정:** 이 문서의 이전 판은 위 세 파라미터를 `config_file`(YAML)로 적용하면 된다고 적었다. Pi에서 `emitter_enabled`와 `enable_auto_white_balance`가 `config_file`에서 unsupported 경고로 무시되었고 런타임 `param set`으로만 적용되었다는 기록이 있어 바로잡는다. 이전 판의 노트북 시험은 카메라가 이전 설정을 유지하고 있어서 설정 파일이 적용된 것인지 구분하지 못했다.
- 카메라는 드라이버를 재시작해도 이전 설정을 유지하는 경우가 있다(노트북에서 자동 화이트밸런스가 꺼진 채로 남아 화면이 붉어진 적이 있다). 그렇다고 이것에 의존하지 말고 **시작할 때마다 적용하고 확인**한다.

## 4. 검증 체크리스트

실행한 뒤 다른 터미널에서 확인한다.

| 항목 | 방법 | 기대 결과 |
|---|---|---|
| 토픽 | `ros2 topic list` | `/camera/camera/color/image_raw`, `/camera/camera/color/camera_info` |
| 해상도·형식 | `ros2 topic echo --once /camera/camera/color/camera_info` | 640×480 |
| 내부 파라미터 | 위 출력의 `k` | 노트북 값 참고: fx 608.59, fy 608.52, cx 327.10, cy 240.58. 장치마다 조금 다를 수 있다 |
| 프레임레이트 | 영상 토픽 구독 후 수신 수 측정 (`day1/camera/measure.py`) | 30 fps에 가까울 것. 노트북 실측 약 27 fps, Pi 확인 이력 29.99 fps |
| 지연 | 메시지 `header.stamp`와 수신 시각의 차 | 노트북 실측 약 36 ms, Pi 확인 이력 평균 약 37.9 ms. 촬영부터 화면까지의 총 지연은 아니다 |
| 프로젝터 | `ros2 param get /camera/camera depth_module.emitter_enabled` | 0 |
| 노출 고정 | `ros2 param get /camera/camera rgb_camera.enable_auto_exposure` | false |

`ros2 topic hz`는 출력이 버퍼링되어 값이 나오지 않는 경우가 있었다. 수신 프레임 수를 직접 세는 방법이 더 확실하다.

## 5. Pi 검증 기록

아래는 하드웨어 담당자가 전달한 2026-10-22 확인 이력이며([`day1/camera/README.md`](../../../day1/camera/README.md)), 원본 로그는 없다. 이 문서의 절차로 Pi에서 다시 실행하면 값을 갱신한다.

| 항목 | 결과 |
|---|---|
| 검증 날짜 | 2026-10-22 (확인 이력) |
| 설치 방식 (apt / 소스 빌드) | apt (`ros-jazzy-realsense2-camera`, `ros-jazzy-realsense2-description`) |
| 패키지·librealsense 버전 | RealSense ROS 4.58.4, librealsense 2.58.4, D435i FW 5.15.1.55 |
| 연결 포트 (USB 3.0 / 2.0) | USB 3 (`lsusb -t` 5000M, 드라이버 USB type 3.2) |
| 수신 fps | 약 29.99 (약 10초 구독, 301 프레임) |
| 지연 (ms) | 평균 약 37.9 (Pi 노드 시계와 `header.stamp`의 차) |
| 내부 파라미터 | fx 608.59, fy 608.52, cx 327.10, cy 240.58 (노트북과 같음) |
| 문제와 해결 | `config_file`의 `emitter_enabled`, `enable_auto_white_balance`가 unsupported 경고로 무시됨 → 노드 실행 후 `ros2 param set`으로 적용. 재시작마다 다시 적용한다 |
| 미확인 | 적외선 프로젝터의 실제 발광 여부, 고정 노출·게인·화이트밸런스 값, 이 문서 절차로의 재실행 |
