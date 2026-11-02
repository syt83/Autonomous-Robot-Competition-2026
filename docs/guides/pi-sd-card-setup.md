# Pi SD 카드 새로 굽기

로봇의 Raspberry Pi 5에 새 SD 카드를 만들어, 기존 카드와 같은 상태로 되돌리는 절차다. 카드에 OS를 쓰는 단계(2~4절)와, 접속한 뒤 로봇 환경을 다시 구축하는 단계(5~7절)로 나뉜다. 코드를 Pi에 반영하는 평소 흐름은 [노트북 개발 → Pi 반영 가이드](laptop-to-pi-workflow.md)를 따른다.

## 배경 (2026-11-02)

기존 카드로 부팅한 Pi가 파일을 가끔 잘못 읽었다.

- `import cv2`가 `libsqlite3`에서 비정상 종료하고, `ros2 launch`가 `KeyError`·`bad marshal data`로 실패했다. 이 때문에 `ready`가 이상하게 실패한 적이 있다.
- `dpkg -V`로 검사할 때마다 틀린 파일이 바뀌었고, 캐시를 비우고 다시 읽으면 맞게 나왔다. 커널 로그에는 SD 입출력 오류나 저전압 기록이 없었다.
- 같은 카드를 노트북 리더기로 3번 읽었을 때는 회차별로 값이 달라진 파일이 없었다. 다만 노트북 리더기는 약 14.5 MB/s로, Pi보다 훨씬 느리게 읽는다.

원인(카드, Pi의 카드 슬롯, Pi 메모리)은 아직 확정하지 못했다. 새 카드로 바꿔 오류가 사라지는지 보는 것이 이 작업의 목적이다. 기존 카드는 백업 이미지가 없어 복제하지 않고 새로 설치한다. 그래서 잘못 읽힌 파일이 옮겨 갈 걱정은 없지만, 아래에 적은 설정을 빠짐없이 다시 맞춰야 한다.

**기존 카드는 지우거나 덮어쓰지 않는다.** 예전 설치 상태를 확인하고 결과를 비교하는 데 쓴다. 헷갈리지 않게 라벨을 붙여 보관한다.

## 1. 로봇 구성 (SD 카드와 맞춰야 하는 것)

| 부품 | 실제 구성 | Pi 쪽 설정 | 근거 |
|---|---|---|---|
| 구동 모터 | Dynamixel **XM430-W210** 2개 (TurtleBot3 waffle용 모터) | 따로 없음. 모터 ID와 통신 속도는 모터 안에 저장되어 있다 | [BOM](../BOM/BOM.md) |
| 모터 제어 보드 | OpenCR 1.0, TurtleBot3 ROS 2 공식 펌웨어 **burger** (V230127R1, 2026-10-25 보드 교체 때 업로드) | `turtlebot3_node`를 `turtlebot3_bringup/param/burger.yaml`로 실행 | 하드웨어 담당 업로드 기록, `tests/Lidar/robot_navigation/launch/robot.launch.py` |
| 라이다 | YDLIDAR X4 Pro (CP210x USB 어댑터) | `ydlidar_ros2_driver`의 `params/X4-Pro.yaml`, 포트 `/dev/ttyUSB0` | [day1/lidar](../../day1/lidar/README.md) |
| 카메라 | RealSense D435i, USB 3.0 포트(파란색) | `realsense2_camera` | [Pi RealSense 설치](camera/pi-realsense-setup.md) |
| 그리퍼 | Feetech STS3215, USB 어댑터(1a86:55d3) | `tests/camera/config/gripper.yaml`의 `/dev/serial/by-id/...` 포트 | `tests/camera/config/gripper.yaml` |

**모터는 waffle용이지만 펌웨어와 Pi 설정은 burger다.** 바퀴 간격(0.160 m)과 반지름(0.033 m)이 burger 값과 같기 때문이다. waffle 펌웨어는 바퀴 간격을 0.287 m로 계산하므로, Pi 쪽 `burger.yaml`과 섞이면 회전량이 틀어진다. 이 조합으로 실제 주행에 성공했으므로 바꾸지 않는다.

**OpenCR 펌웨어는 SD 카드가 아니라 OpenCR 보드 안에 있다.** SD 카드를 바꿔도 펌웨어는 그대로이므로 다시 올리지 않는다. OpenCR 보드를 교체했을 때만 Pi에서 아래처럼 **`burger.opencr`**를 올린다. `waffle.opencr`를 올리지 않는다.

```bash
# 업로더(32비트 ARM) 실행용, 새 카드에서 처음 한 번
sudo dpkg --add-architecture armhf
sudo apt update && sudo apt install libc6:armhf

cd ~
wget https://github.com/ROBOTIS-GIT/OpenCR-Binaries/raw/master/turtlebot3/ROS2/latest/opencr_update.tar.bz2
tar -xf opencr_update.tar.bz2
cd opencr_update
./update.sh /dev/ttyACM0 burger.opencr
```

2026-10-25 업로드 때 `burger.opencr`의 SHA256은 `6b445fde733740e9aa35b00ec41843305a609ec3bd9ef602e7bcde415168b1be`였다. 내려받은 묶음이 새 버전으로 바뀌었으면 해시가 다를 수 있다. 업로드가 실패하면 SW2를 누른 채 RESET을 눌렀다 떼서 부트로더 모드로 들어간 뒤 다시 실행한다.

OpenCR와 그리퍼는 `/dev/serial/by-id/` 경로로 연다. 이 경로는 장치의 일련번호로 정해지므로 새 카드에서도 같다. 따로 udev 규칙을 만들 필요는 없는 것으로 보지만, 기존 카드에 직접 만든 규칙이 있었는지는 아직 확인하지 않았다(8절).

## 2. 준비물

- 64 GB 이상 microSD 카드
- SD 카드 리더기
- Raspberry Pi Imager가 설치된 PC

## 3. Imager 설정

| 항목 | 선택 |
|---|---|
| 장치 | Raspberry Pi 5 |
| 운영체제 | Other general-purpose OS → Ubuntu → **Ubuntu Server 24.04 LTS (64-bit)** |
| 저장소 | 새 SD 카드. 용량을 보고 PC의 다른 디스크가 아닌지 꼭 확인한다 |

ROS 2 Jazzy는 Ubuntu 24.04에서만 쓸 수 있으므로 다른 버전을 고르지 않는다.

설정 편집(Edit Settings)에서 아래 값을 넣는다.

| 항목 | 값 |
|---|---|
| 호스트 이름 | `pi` |
| 사용자 이름 | `pi` (스크립트가 `/home/pi`를 쓰므로 반드시 이 이름) |
| 비밀번호 | 팀에서 정한 값. 이 문서나 채팅에 적지 않는다 |
| Wi-Fi | SSID `heworld`, 비밀번호, 국가 `KR` |
| 시간대 | `Asia/Seoul` |
| SSH | 켜기, **공개 키만 허용**, 접속할 노트북의 공개 키를 붙여 넣는다 |

공개 키는 노트북의 `~/.ssh/id_ed25519.pub` 내용이다. 공개해도 되는 값이며, 비밀 키(`id_ed25519`)는 절대 붙여 넣지 않는다. 현재 쓰는 노트북 키:

```
ssh-ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIK7NiAefhNNAwrkaSO3aNgEGKCPyUKhou7HUDIiYDNvJ crocky-laptop
```

## 4. 쓰기와 첫 부팅

1. 쓰기가 끝난 뒤 Imager의 확인(verify)까지 기다린다.
2. Pi 전원을 끈 상태에서 카드를 꽂고 켠다.
3. 첫 부팅은 초기 설정 때문에 2~3분 걸릴 수 있다. 중간에 전원을 끄지 않는다.
4. 공유기 관리 화면이나 모니터에서 `ip a`로 **Pi의 새 IP 주소**를 확인해 노트북 작업자에게 알린다. 이전 주소(10.226.155.248)와 달라질 수 있다.
5. 노트북에서 접속한다. 같은 주소로 예전 Pi에 접속한 적이 있으면 호스트 키가 바뀌었다는 경고가 나오므로, 그 주소의 예전 키를 지운 뒤 접속한다.

```
ssh-keygen -R <Pi IP>
ssh pi@<Pi IP>
```

카드를 굽는 사람의 작업은 여기까지다. ROS나 드라이버는 설치하지 않는다.

## 5. 시스템 패키지와 드라이버

Pi가 인터넷에 연결된 상태에서 한다. 경기장에서는 인터넷이 없을 수 있으므로 대회 전에 끝낸다.

| 순서 | 할 일 | 참고 |
|---|---|---|
| 1 | ROS 2 Jazzy와 빌드 도구(`ros-dev-tools`, `python3-colcon-common-extensions`, `python3-rosdep`) | [노트북 개발 → Pi 반영 가이드](laptop-to-pi-workflow.md) |
| 2 | RealSense (`ros-jazzy-realsense2-camera`, `ros-jazzy-realsense2-description`) | [Pi RealSense 설치](camera/pi-realsense-setup.md) |
| 3 | `twist_mux`, `pyserial`, `video`·`dialout` 그룹 | `tests/camera/scripts/pi_setup.sh` |
| 4 | TurtleBot3 노드(`turtlebot3_node`, `turtlebot3_bringup`) | 예전에 apt로 깔았는지 소스로 빌드했는지는 기존 카드에서 확인한다(8절). `/cmd_vel` 타입은 `TwistStamped`여야 한다 |
| 5 | `~/ros2_ws`에 라이다 드라이버 소스 빌드 (YDLidar-SDK 1.2.20, `ydlidar_ros2_driver` 1.0.1) | [day1/lidar](../../day1/lidar/README.md) |
| 6 | 비밀번호 없는 sudo | `ready`가 파이프라인을 시스템 서비스로 띄울 때 필요하다. 비밀번호를 아는 사람이 Pi에서 직접 설정한다 |

`burger.yaml`과 `X4-Pro.yaml`은 설치한 패키지 안의 파일을 그대로 읽는다. 기존 카드에서 이 파일을 손으로 고쳤다면 새로 설치할 때 그 수정이 사라지므로, 기존 카드의 파일과 비교한다(8절). 저장소의 [day1/lidar/X4-Pro.yaml](../../day1/lidar/X4-Pro.yaml)은 비교용 기록이다.

## 6. 팀 코드 올리기

팀 코드는 노트북에서 `tests/camera/scripts/deploy_to_pi.sh`로 올린다. 이 스크립트는 아래 5개 패키지를 Pi의 `~/nav_ws/src`에 복사하고 빌드한다.

| 패키지 | 저장소 위치 | 내용 |
|---|---|---|
| `cube_perception` | `tests/camera` | 카메라, 큐브 접근, 그리퍼, 실행 스크립트(`pi_mission_test.sh`, `mission_go.py`) |
| `robot_interfaces` | `tests/interfaces/robot_interfaces` | `/perception/cube` 메시지 |
| `robot_navigation` | `tests/Lidar/robot_navigation` | 라이다 주행 (B 파트) |
| `mission1` | `tests/mission1` | 임무 1 격자 주행. 시뮬레이션은 보내지 않는다 |
| `mission2` | `tests/mission2` | 임무 2 경기 노드, 판단 로직, 설정. 시뮬레이션·테스트는 보내지 않는다 |

```
tests/camera/scripts/deploy_to_pi.sh pi@<Pi IP>
```

이 스크립트는 노트북 작업 폴더의 현재 상태를 그대로 보낸다. 커밋하지 않은 변경도 함께 간다.

**기존 카드에 올라가 있던 코드는 `main`(fc372b5)에, 아직 PR하지 않은 임무 1 수정(`fix/mission1-start-real` 브랜치: 출발·정지 신호 개선, 출발 칸 벽 인식 허용 범위)을 더한 상태다.** 이 수정이 `main`에 들어가기 전에는 `main`만 올리면 기존 카드와 같아지지 않는다. 그 사이에 올릴 때는 이 브랜치를 받아 올리고, 다른 팀원의 커밋하지 않은 변경이 섞이지 않았는지 `git status`로 먼저 확인한다.

`main`에 들어간 뒤에는 `main`을 받아 올리면 된다.

## 7. 검증

| 항목 | 방법 | 기대 결과 |
|---|---|---|
| 파일 읽기 | 캐시를 비우고(`sudo sh -c "echo 3 > /proc/sys/vm/drop_caches"`) `sudo dpkg -V`를 여러 번 실행 | 매번 바뀌는 불일치가 없다 |
| USB 장치 | `lsusb` | OpenCR(0483:5740), 라이다(10c4:ea60), 그리퍼(1a86:55d3), RealSense가 모두 보인다 |
| 모터 | 파이프라인을 띄운 뒤 `/battery_state`, `/odom` 수신 확인 | 배터리 전압이 나오고 오도메트리가 들어온다 |
| 센서 | 카메라 영상과 `/scan` 수신 확인 | 카메라 약 30 fps, 라이다 약 11.5 Hz |
| 코드 | 기존 카드의 `~/nav_ws/src`와 새 카드의 같은 폴더를 비교 | 차이가 없다 |
| 임무 실행 | `tests/mission1/scripts/mission1.sh ready` 뒤 `go` | 준비 완료, 정상 주행 |
| 장시간 대기 | `ready` 뒤 카메라를 켠 채 60분 대기 후 `go` | 노드가 살아 있고 정상 출발한다 |

새 카드에서 파일 읽기 오류가 사라지면 기존 카드 문제로 본다. 새 카드에서도 오류가 남으면 Pi의 카드 슬롯이나 메모리를 의심하고, USB 저장 장치 부팅이나 예비 Pi로 확인한다.

## 8. 기존 카드에서 확인할 것

기존 카드를 노트북 리더기에 꽂아 읽기만 한다. 아래는 저장소에 기록되지 않아 기존 카드에서만 알 수 있다.

- TurtleBot3 패키지 설치 방식(apt 또는 `~/ros2_ws` 소스)과 버전
- `~/ros2_ws/src`에 들어 있는 패키지 목록과 각 버전
- `burger.yaml`, `X4-Pro.yaml`을 손으로 고쳤는지
- `/etc/udev/rules.d/`의 직접 만든 규칙
- 직접 설치한 apt·pip 패키지
- `~/.bashrc`의 환경 변수 (`ROS_DOMAIN_ID=30` 등)
- `~/nav_ws/src`의 팀 코드 (6절 비교용)
- `~/mission_logs`, `~/bags`의 기록 (필요하면 노트북으로 옮긴다)
