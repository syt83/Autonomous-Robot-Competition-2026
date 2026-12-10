# 임무 2 실행: ready → go → stop

노트북에서 `mission2.sh` 하나로 Pi의 임무 2를 띄우고(ready), 출발시키고(go), 멈춥니다(stop). 경기 기록도 이 스크립트로 가져옵니다(fetch).

```bash
cd src/mission2/mission2/scripts
./mission2.sh ready pi@<Pi IP>   # 1. 전체를 띄우고 출발 준비가 될 때까지 기다림 (로봇은 안 움직임)
./mission2.sh check              #    (오래 기다렸거나 노트북을 덮었다 열었으면) 출발 전 점검. 로봇은 안 움직임
./mission2.sh go                 # 2. 시작 신호에 맞춰 출발. 끝나면 바로 PC를 logout
./mission2.sh stop               # 3. 연습 뒤 정지 (대회 중에는 쓰지 않음)
./mission2.sh fetch              # 4. 경기 기록을 노트북 ~/bags/mission2로 가져옴
```

Pi 주소는 처음 한 번만 적으면 `~/.mission2_pi`에 기억합니다.

## 처음 한 번 준비

1. **코드 올리기**: 노트북에서 `src/mission2/deploy_to_pi.sh pi@<Pi IP>`. Pi의 `~/mission2_ws`에 보내고 빌드합니다. 임무 1(`~/nav_ws`)과는 따로 있어 섞이지 않습니다. 코드를 바꿀 때마다 다시 합니다.
2. **Pi에 비밀번호 없는 sudo**: ready가 전체를 시스템 서비스로 띄우기 때문입니다. 임무 1에서 이미 했다면 그대로 됩니다.
3. **ssh 키**를 쓰면 ready 때 비밀번호를 묻지 않습니다. 비밀번호를 쓰면 ready에서 한 번만 묻고, go는 ready의 연결을 다시 써서 묻지 않습니다.

## 1. ready

```bash
./mission2.sh ready pi@<Pi IP>
./mission2.sh ready gripper_hardware:=false   # 서보 없이 (책상 시험)
./mission2.sh ready record:=false             # 기록 없이
```

하는 일:
- 이전에 떠 있던 임무 2 프로세스를 모두 내립니다 (녹화 파일도 닫음).
- `pi_mission2.sh`로 전체를 띄웁니다: 모터·LiDAR, 카메라·큐브 인식, 그리퍼, `mission2_node`, twist_mux, 출발 대기 노드(`mission2_starter`), 경기 기록.
- 출발 준비가 되면 "준비 완료"를 출력하고 끝납니다. 준비는 LiDAR(/scan)와 경계 추정이 들어오고, 그리퍼가 열려(OPEN) 있다는 뜻입니다. 2분 안에 안 되면 로그 마지막 줄을 보여 줍니다.

Pi 쪽 로그는 `~/mission_logs/mission2_<시각>.log`입니다.

**로봇은 출발 칸 중심에 중앙(큐브)을 보게 놓습니다.** 출발 돌진과 중앙 좌표(`config/mission2.yaml`의 `fsm_center_x_m: 1.70`, `fsm_center_y_m: 0.0`)가 이 자세를 가정합니다. 다른 방향으로 놓으면 그 값을 바꿔야 합니다.

중앙 좌표는 **go를 받은 순간의 자세**를 기준으로 셉니다 (2026-11-12). 그래서 ready 뒤에 로봇을 들어 옮기거나 돌려도 됩니다. go 순간에 출발 칸에서 중앙을 보고 있으면 됩니다. 전에는 ready 때 자세가 기준이라, 2026-11-04 대회에서 ready 뒤 169° 돌려 놓은 로봇이 중앙 반대쪽으로 돌진했습니다.

## 2. go

```bash
./mission2.sh go
```

시작 신호에 맞춰 실행합니다. 끝나면 걸린 시간을 보여 주고 ssh 연결을 닫습니다. ready 연결이 끊겨 있으면(노트북 절전, Wi-Fi 끊김) 새로 접속하고, 보내는 중 끊기면 한 번 더 보냅니다. 두 번째 go는 `mission2_node`가 무시합니다.

`ready` 뒤 오래 기다렸으면 go 전에 `./mission2.sh check`로 파이프라인과 출발 대기 노드가 살아 있는지 봅니다 (로봇은 안 움직임).

`ready`는 Pi의 linger를 확인하고 `stop`까지 Pi 시계 동기화(NTP)를 끕니다. 대기 중 시계가 바뀌면 노드 타이머가 멈추기 때문입니다. ROS 통신은 Pi 안에서만 합니다 (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`). **그 뒤 PC를 logout하고 경기장에서 20 cm 밖으로 나갑니다** (규정: 실행 명령 뒤 통신하면 실격). go는 로봇 상태를 보지 않습니다.

### go가 빠른 이유

| 걸리는 곳 | 임무 1 | 임무 2 |
|---|---|---|
| ssh 접속 | ready의 연결을 다시 씀 | 같음 |
| ROS 불러오기, 새 프로세스로 노드 찾기 (1초 넘게) | go 때마다 함 | **안 함**. ready 때 띄운 출발 대기 노드가 서비스를 미리 찾아 둠. go는 Pi의 `~/.mission2/go`(FIFO)에 `go` 한 줄만 씀 |
| 그리퍼 열기 | — | **안 함**. 켜질 때 이미 열려 있으면 바로 출발 |
| 출발 직후 | — | 출발 돌진: 안전 규칙 없이 최고 회전(2.84 rad/s)으로 중앙을 보고 최고 속도(0.26 m/s)로 0.5 m |

노트북 한 대에서 잰 값(2026-11-03, 서보 없는 그리퍼, 가짜 LiDAR): FIFO에 `go`를 쓴 순간부터 첫 주행 명령까지 **51 ms**, 출발 서비스 응답 3 ms. 실제로는 여기에 ssh로 한 줄 보내는 시간(같은 Wi-Fi에서 보통 수십 ms)이 더해집니다. Pi에서 직접 잰 값은 아직 없습니다.

## 3. stop

```bash
./mission2.sh stop
```

출발 대기 노드에 `stop`을 보내 바퀴를 먼저 멈추고, 전체를 내립니다. 녹화는 SIGINT로 닫아 파일이 깨지지 않게 합니다. ssh를 새로 열고 여러 번 시도해서, ready의 연결이 끊겼어도 닿습니다. 닿지 않으면 전원으로 멈춥니다.

## 4. 경기 기록 (fetch)

ready부터 stop까지 Pi의 `~/bags/mission2/rec_<시각>/`에 mcap으로 남습니다. 출발 전부터 기록하므로 출발 순간도 들어 있습니다. 카메라 영상은 크기가 커서 넣지 않고 인지 결과만 남깁니다.

| 토픽 | 내용 |
|---|---|
| `/scan`, `/odom`, `/tf`, `/tf_static` | LiDAR, 오도메트리 |
| `/cmd_vel`, `/cmd_vel_approach` | 실제 바퀴 명령, mission2_node 명령 |
| `/perception/cube`, `/perception/boundary` | 카메라 큐브, 노란 경계 |
| `/mission2_node/status` | 상태와 동작 이름·이유 (예: `HOLD/PARK PARK_WAIT: facing the corner`) |
| `/mission2_node/opponents` | 상대 추적 결과 (JSON) |
| `/mission2_node/enabled`, `/mission2_node/ready` | 출발·정지 시각, 준비 상태 |
| `/gripper_node/state`, `/gripper_node/feedback` | 그리퍼 상태(HOLDING 등), 위치·부하 |
| `/rosout` | 모든 노드의 로그 |

```bash
./mission2.sh fetch                                  # Pi → 노트북 ~/bags/mission2
ros2 bag info ~/bags/mission2/rec_<시각>
ros2 bag play ~/bags/mission2/rec_<시각>             # 다시 틀어 rviz나 ros2 topic echo로 본다
```

녹화는 저장소에 넣지 않습니다 (용량).

## Pi에서 직접 할 때

노트북 스크립트 없이 Pi 터미널에서:

```bash
~/mission2_ws/src/mission2/scripts/pi_mission2.sh           # 전체 띄우기 (launch 인자를 뒤에 붙일 수 있음)
cat ~/.mission2/ready                                        # 있으면 준비 완료
echo go > ~/.mission2/go                                     # 출발
echo stop > ~/.mission2/go                                   # 정지 (바퀴만. 전체는 Ctrl+C)
```

## 문제가 생기면

| 증상 | 확인 |
|---|---|
| ready가 "2분 안에 준비되지 않았습니다" | 출력된 로그 줄을 본다. `준비 안 됨`이 계속이면 LiDAR(`/scan`)나 그리퍼가 안 뜬 것이다. 서보 없이 시험하면 `gripper_hardware:=false` |
| ready가 "이전 프로세스가 남아 있습니다" | 한 번 더 ready. 그래도 같으면 Pi를 재부팅 |
| go가 "출발 신호를 보내지 못했습니다" | ready가 끝나지 않았거나, 그 뒤 전체가 내려갔거나, ssh 연결이 끊겼다. ready부터 다시 |
| go 뒤 로봇이 안 움직임 | 기록의 `/mission2_node/status`를 본다. `SAFE_STOP`이면 이유가 같이 있다 |
| stop이 Pi에 닿지 않음 | 전원으로 멈춘다 |

## 파일

| 파일 | 실행 위치 | 내용 |
|---|---|---|
| `mission2.sh` | 노트북 | ready / go / stop / fetch |
| `pi_mission2.sh` | Pi | 환경을 불러오고 `ros2 launch mission2 mission2.launch.py` |
| `../mission2/starter.py` | Pi (launch가 띄움) | 출발 대기 노드. FIFO의 `go`·`stop`을 받아 `/mission2_node/enable`을 부르고, 준비되면 `~/.mission2/ready`를 만든다 |
| `../launch/mission2.launch.py` | Pi | 전체. 경기 기록은 `record:=true`(기본) |
