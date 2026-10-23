# 노트북 개발 → Pi 반영 가이드

노트북(WSL)에서 코드를 작성하고, git을 통해 로봇의 Raspberry Pi 5에 반영하는 방법과 주의할 점을 정리한다. 협업·PR 규정은 [AGENTS.md](../../AGENTS.md)를 따른다.

## 1. 기본 원칙

- **GitHub 저장소가 기준이다.** 코드는 노트북에서 고쳐 PR로 합치고, Pi는 `git pull`로 받기만 한다.
- **경기 시점에 Pi 안에 들어 있는 코드만 의미가 있다.** 대회 규정은 완전 온보드 자율, 경기장 공개 후 코드·파라미터 수정 금지, 시작 후 통신 금지다. 코드를 어디서 작성했는지는 규정과 무관하다. ([규정 정리 PDF](../rules/창원대_자율로봇경진대회_규정_정리.pdf))
- **Pi에서는 코드를 고치지 않는다.** Pi의 `git status`는 항상 깨끗해야 한다.

```
노트북(WSL) 편집 → 브랜치 push → PR → 리뷰 → 사람이 merge → GitHub main
                                                           ↓ git pull --ff-only
                                                        Pi: colcon build → 실행·시험
```

## 2. 환경 구성

| 위치 | OS | 용도 |
|---|---|---|
| 노트북 | WSL2 Ubuntu 24.04 | 코드 작성, 알고리즘 시험, git, PR |
| Pi 5 | Ubuntu 24.04 + ROS 2 Jazzy | 빌드, 하드웨어 시험, 경기 실행 |

WSL의 Ubuntu 버전이 24.04가 아니면 ROS 2 Jazzy를 쓸 수 없다. 기존 배포판은 그대로 두고 24.04를 추가 설치한다.

```
wsl --install -d Ubuntu-24.04
```

## 3. Pi 최초 설정 (한 번만)

### 3.1 git 설치

```
sudo apt update && sudo apt install -y git
```

### 3.2 GitHub 인증: 읽기 전용 Deploy Key

저장소가 private이므로 인증이 필요하다. Pi는 코드를 받기만 하므로 푸시 권한이 없는 Deploy Key를 쓴다.

```
ssh-keygen -t ed25519 -f ~/.ssh/id_ed25519_repo -C "robot-pi"
cat ~/.ssh/id_ed25519_repo.pub
```

1. 출력된 공개키를 GitHub 저장소 **Settings → Deploy keys → Add deploy key**에 등록한다. **Allow write access는 체크하지 않는다.** 저장소 설정은 소유자가 직접 해야 한다.
2. Pi의 `~/.ssh/config`에 다음을 추가한다.

```
Host github.com
  IdentityFile ~/.ssh/id_ed25519_repo
  IdentitiesOnly yes
```

3. 접속을 확인한다.

```
ssh -T git@github.com
```

### 3.3 저장소 클론

저장소 루트를 colcon 워크스페이스로 사용한다. `src/`, `.gitignore`(`build/`, `install/`, `log/` 제외)가 이미 갖춰져 있다.

```
git clone git@github.com:syt83/Autonomous-Robot-Competition-2026.git ~/robot_ws
git -C ~/robot_ws config pull.ff only
```

`pull.ff only`는 Pi에서 병합 커밋이 생기는 것을 막는다.

### 3.4 빌드 도구

ROS 2 Jazzy가 설치된 상태에서 설치한다.

```
sudo apt install -y ros-dev-tools python3-colcon-common-extensions python3-rosdep
```

### 3.5 카메라 드라이버

RealSense D435i 드라이버는 노트북에 설치한 것을 Pi에서 쓸 수 없으므로 Pi에도 따로 설치한다. 절차와 검증 체크리스트는 [Pi RealSense D435i 드라이버 설치와 검증](camera/pi-realsense-setup.md)을 따른다.

## 4. 평소 작업 흐름

### 4.1 노트북: 코드 작성과 PR

```
git switch main && git pull
git switch -c feature/<주제>
# 코드 수정
git add <파일> && git commit -m "feat: ..."
git push -u origin feature/<주제>
```

이후 GitHub에서 PR을 열고, 리뷰를 받은 뒤 사람이 merge한다. PR 작성 규칙은 [AGENTS.md](../../AGENTS.md)를 따른다.

### 4.2 Pi: merge된 코드 반영

```
cd ~/robot_ws
git pull --ff-only
colcon build --symlink-install --base-paths src
source install/setup.bash
ros2 launch robot_bringup sensors.launch.py
```

실행은 bringup 패키지 기준으로 한다. 자세한 내용은 [4.5 bringup 패키지로 실행하기](#45-bringup-패키지로-실행하기)를 따른다.

### 4.3 merge 전에 Pi에서 먼저 시험할 때

```
git fetch
git switch feature/<주제>
git pull --ff-only
colcon build --symlink-install --base-paths src
# 시험 후 반드시 main으로 복귀
git switch main
```

### 4.4 현장 조정이 필요한 값

HSV 범위, 속도, 임계값 같은 값은 코드에 직접 쓰지 않고 패키지 안의 설정 파일(YAML)로 분리한다. 경기장 공개 후에는 파라미터 파일도 수정할 수 없으므로 사전에 확정해 둔다.

### 4.5 bringup 패키지로 실행하기

로봇 동작은 `robot_bringup` 패키지의 launch 파일로 실행한다. 저장소 파일을 경로로 바로 실행하는 방식(`python3 xxx.py`, `ros2 launch ./xxx.launch.py`)은 `day1/`, `tests/`에서 하드웨어를 한 번 확인할 때만 쓴다.

| | 저장소 파일 바로 실행 | bringup 패키지 |
|---|---|---|
| 용도 | 1회성 하드웨어 점검 | 개발 중 시험, 경기 실행 |
| 설정 파일 경로 | 실행 위치에 따라 깨질 수 있음 | `get_package_share_directory`로 찾아 위치와 무관 |
| 여러 노드 | 터미널마다 따로 실행 | launch 파일 하나로 실행 |
| 경기 대응 | 어려움 | `systemd`로 SSH 종료 후에도 유지, 태그로 버전 고정 |

#### 패키지 구조

```
src/robot_bringup/
├── package.xml
├── CMakeLists.txt        # install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
├── launch/
│   ├── lidar.launch.py
│   ├── camera.launch.py
│   ├── sensors.launch.py
│   └── twist_mux.launch.py
└── config/
    ├── ydlidar_x4_pro.yaml
    ├── realsense_color.yaml
    ├── sensor_mounts.yaml
    └── twist_mux.yaml
```

2026-10-23 기준 `robot_bringup` 패키지는 아직 없다. launch 파일 초안은 [tests/Lidar](../../tests/Lidar/README.md)에 있으며, 패키지를 만들 때 옮긴다.

#### 처음 한 번: 의존 패키지 설치

`ydlidar_ros2_driver`, `realsense2_camera`, `twist_mux`가 Pi에 설치되어 있어야 한다. 경기장에서는 인터넷이 없다고 가정하므로 미리 설치해 둔다.

| 패키지 | 설치 방법 |
|---|---|
| `realsense2_camera` | apt 설치. [Pi RealSense 설치 가이드](camera/pi-realsense-setup.md) |
| `twist_mux` | `sudo apt install -y ros-jazzy-twist-mux` |
| `ydlidar_ros2_driver` | apt 패키지가 없어 YDLidar-SDK와 함께 소스 빌드한다. Pi에는 별도 워크스페이스 `~/ros2_ws`에 빌드되어 있다. ([Day 1 라이다 기록](../../day1/lidar/README.md)) |

`robot_bringup`은 `~/ros2_ws`의 라이다 드라이버를 찾아야 하므로, 빌드와 실행 전에 `source` 순서를 지킨다.

```
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash     # ydlidar_ros2_driver
cd ~/robot_ws
colcon build --symlink-install --base-paths src
source ~/robot_ws/install/setup.bash    # robot_bringup
```

#### 빌드와 실행

```
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/robot_ws
git pull --ff-only
colcon build --symlink-install --base-paths src
source install/setup.bash

ros2 launch robot_bringup lidar.launch.py                         # 라이다만
ros2 launch robot_bringup lidar.launch.py port:=/dev/ttyUSB1      # 포트 변경
ros2 launch robot_bringup sensors.launch.py                       # 라이다 + 카메라 + TF
ros2 launch robot_bringup sensors.launch.py use_camera:=false     # 카메라 제외
```

새 터미널을 열 때마다 위의 `source` 세 줄(`/opt/ros/jazzy`, `~/ros2_ws`, `~/robot_ws`)이 순서대로 필요하다. `~/.bashrc`에 넣어 두면 편하다.

#### 동작 확인

```
ros2 node list                               # 노드가 떠 있는지
ros2 topic hz /scan                          # 라이다 약 10 Hz
ros2 topic hz /camera/color/image_raw        # 카메라 프레임 수신
ros2 run tf2_ros tf2_echo base_link laser_frame
```

#### 수정 후 다시 빌드해야 하는 경우

`--symlink-install`로 빌드하면 설치 폴더가 소스 파일을 링크로 가리키므로, 기존 launch·yaml·Python 파일 내용을 고친 것은 다시 빌드하지 않아도 반영된다. 아래 경우에는 `colcon build`를 다시 실행한다.

- 파일을 새로 추가하거나 삭제했을 때
- `package.xml`, `CMakeLists.txt`, `setup.py`를 고쳤을 때
- C++ 코드를 고쳤을 때

## 5. 경기 대비

1. **동결과 태그:** 마감일에 `main`을 확정하고 태그(예: `v1.0-freeze`)를 단다. Pi에서는 `git fetch --tags && git checkout v1.0-freeze` 후 빌드하고, 이후 코드와 파라미터 파일을 건드리지 않는다.
2. **인터넷 없이 동작:** 경기장에서는 GitHub나 `pip install`에 접근할 수 없다고 가정한다. 의존성은 미리 설치하고, 실행 중 다운로드나 외부 DNS에 의존하지 않는다.
3. **한 번의 명령으로 시작:** 심판 감독 아래 PC에서 실행 명령만 보내고 로그아웃한다. SSH를 끊어도 프로그램이 유지되도록 `systemd` 서비스나 `launch` 스크립트로 구성한다. 시작 신호 전에는 움직이지 않고 대기해야 한다.
4. **현장 네트워크:** 주최측 공유기에 DHCP로 접속하게 하고, SSID나 고정 IP를 코드에 쓰지 않는다.
5. **시작 트리거:** 대기 상태에서 출발시키는 방식은 주최측에 사전 확인이 필요하다. ([아키텍처 문서](../architecture/README.md)의 미결정 사항)
6. **리허설:** "Pi 전원 켜기 → 실행 명령 한 번 → SSH 끊기 → 정상 주행" 흐름을 경기 전에 반복해 확인한다.

### 5.1 systemd로 bringup 실행 (예시)

SSH를 끊어도 bringup launch가 유지되도록 서비스로 등록하는 예시다. 실제로 쓸 최상위 launch 파일 이름과 사용자 이름은 정해지면 바꾼다. 시작 트리거 방식이 정해지지 않았으므로, 서비스가 시작되어도 시작 신호 전에는 로봇이 움직이지 않도록 노드 쪽에서 처리해야 한다.

`/etc/systemd/system/robot.service`:

```
[Unit]
Description=Robot bringup
After=network.target

[Service]
User=<Pi 사용자>
ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash && source /home/<Pi 사용자>/ros2_ws/install/setup.bash && source /home/<Pi 사용자>/robot_ws/install/setup.bash && ros2 launch robot_bringup sensors.launch.py'
Restart=on-failure

[Install]
WantedBy=multi-user.target
```

```
sudo systemctl daemon-reload
sudo systemctl start robot       # 실행 명령 한 번
journalctl -u robot -f           # 로그 확인
sudo systemctl stop robot
```

경기 규정상 전원을 켜자마자 자동으로 출발하면 안 될 수 있으므로, 주최측 확인 전에는 `systemctl enable`로 부팅 시 자동 실행을 켜지 않는다.

## 6. 주의할 점

| 주의점 | 이유와 방법 |
|---|---|
| Pi에서 직접 고치지 않는다 | 노트북과 내용이 갈라져 충돌한다. 급하게 고쳤다면 같은 내용을 노트북에서 브랜치로 옮겨 PR로 올린다. |
| 빌드는 Pi에서 한다 | 노트북(x86)에서 빌드한 결과물은 Pi(arm64)에서 실행되지 않는다. |
| 문서·PDF·이미지는 Pi 동작에 영향이 없다 | `colcon`은 `package.xml`이 있는 패키지만 빌드한다. `--base-paths src`로 빌드 범위를 `src/`로 한정하면 `docs/` 아래 파일이 패키지로 오인될 일이 없다. |
| 런타임 파일은 패키지 안에 둔다 | 설정·모델 파일을 `docs/`나 저장소 루트 상대경로(`../../...`)로 읽으면 설치 후 경로가 어긋난다. 패키지 경로(`get_package_share_directory`)로 읽는다. |
| 대용량 파일을 올리지 않는다 | 영상, rosbag, 학습 데이터가 들어가면 Pi의 `git pull`이 느려진다. [.gitignore](../../.gitignore)에 제외 규칙이 있다. |
| Pi에서 push하지 않는다 | Deploy Key가 읽기 전용이며, `main` 직접 push는 규정 위반이다. |
| 한 Pi를 여럿이 쓸 때 | 같은 폴더에서 서로 다른 브랜치를 체크아웃하면 서로 덮어쓴다. 쓰는 동안 다른 사람이 건드리지 않거나 폴더를 따로 클론한다. |
| 시험 후 `main`으로 복귀한다 | 브랜치를 체크아웃한 채 두면 다음 사람이 의도하지 않은 코드를 실행한다. |

## 7. 자주 겪는 문제

| 증상 | 확인할 것 |
|---|---|
| `git pull`이 거부됨 (`Not possible to fast-forward`) | Pi에서 로컬 커밋이 생긴 상태. 커밋 내용을 노트북 저장소로 옮긴 뒤 Pi 브랜치를 `git reset --hard origin/<브랜치>`로 맞춘다. 사람이 판단해서 실행한다. |
| `Permission denied (publickey)` | Deploy Key 등록 여부, `~/.ssh/config`의 `IdentityFile` 경로를 확인한다. |
| 빌드 결과가 반영되지 않음 | `source install/setup.bash`를 다시 실행했는지 확인한다. |
| `Package 'robot_bringup' not found` | `colcon build`를 했는지, 현재 터미널에서 `source install/setup.bash`를 했는지 확인한다. |
| launch 중 `ydlidar_ros2_driver`·`realsense2_camera`·`twist_mux`를 찾지 못함 | 의존 패키지가 설치되지 않았거나 `~/ros2_ws/install/setup.bash`를 `source`하지 않은 상태. 4.5절의 설치 표와 `source` 순서를 확인한다. |
| `package.xml` 중복 오류 | `--base-paths src` 없이 빌드해 다른 폴더의 파일을 읽었는지 확인한다. |
