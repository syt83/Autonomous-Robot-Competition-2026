# 대회 당일 실행 안내 (임무 1·임무 2)

노트북에서 Pi를 켜고 각 임무를 처음부터 실행하는 명령을 순서대로 모았습니다. 명령은 모두 **노트북의 저장소 루트**에서 실행합니다.

2026-11-04 확인: Pi(`10.129.100.248`)에 임무 1(`~/nav_ws`)과 임무 2(`~/mission2_ws`)가 이 저장소의 `src/mission1`, `src/mission2`와 같은 코드로 올라가 있고, 두 임무 모두 `ready` → 준비 완료 → `stop`까지 오류 없이 되는 것을 확인했습니다.

## 0. 공통 준비 (한 번)

```bash
git pull                                   # main 최신
ping -c3 <Pi IP>                           # Pi가 보이는지. IP는 Wi-Fi(핫스팟)마다 바뀐다
ssh pi@<Pi IP> 'uptime; iw dev wlan0 get power_save'
```

- Pi는 SSH 키로만 로그인합니다. 이 노트북 키가 Pi `~/.ssh/authorized_keys`에 있어야 합니다.
- Wi-Fi 절전이 켜져 있으면 Pi가 몇 초~몇 분씩 안 보여 `go`가 늦거나 안 갈 수 있습니다. 두 임무의 `ready`가 매번 끄지만, 재부팅하면 다시 켜지므로 `ready` 전에 Pi가 보이지 않으면 `ssh pi@<Pi IP> 'sudo iw dev wlan0 set power_save off'`를 먼저 실행합니다.
- **임무를 바꿀 때는 반드시 앞 임무를 `stop`한 뒤 다음 임무를 `ready`합니다.** 두 임무가 같은 모터·LiDAR·카메라를 씁니다.

## 1. 코드 올리기 (코드를 바꿨을 때만)

```bash
src/mission1/deploy_to_pi.sh pi@<Pi IP>    # 임무 1 → Pi ~/nav_ws (기존 코드는 ~/nav_ws_src_backup_<시각>)
src/mission2/deploy_to_pi.sh pi@<Pi IP>    # 임무 2 → Pi ~/mission2_ws (기존 코드는 ~/mission2_ws_src_backup_<시각>)
```

## 2. 임무 1 (큐브 찾아 잡고 출발 칸으로)

```bash
cd src/mission1/mission1/scripts
./mission1.sh ready pi@<Pi IP>   # 띄우고 "준비 완료"까지 기다림 (로봇은 안 움직임). 미니맵은 ./mission1.sh ready mini
./mission1.sh go                 # 시작 신호에 맞춰 출발. 끝나면 바로 PC logout, 경기장 20 cm 밖으로
./mission1.sh stop               # 연습 때만. 대회 중에는 쓰지 않음
```

- 로봇은 출발 칸에 놓습니다. 출발 칸 좌표는 벽으로 직접 계산하므로 방향을 맞출 필요는 없습니다 ([mission1/README.md](../../src/mission1/mission1/README.md)).
- Pi 쪽 로그: `~/mission_logs/mission1_<시각>.log`

## 3. 임무 2 (중앙 큐브를 잡아 끝까지 지키기)

```bash
cd src/mission2/mission2/scripts
./mission2.sh ready pi@<Pi IP>   # 대회 경기장(3.6 m) 설정으로 띄우고 "준비 완료"까지 기다림 (로봇은 안 움직임)
./mission2.sh go                 # 시작 신호에 맞춰 출발. 끝나면 바로 PC logout, 경기장 20 cm 밖으로
./mission2.sh stop               # 연습 때만
./mission2.sh fetch              # 경기 기록을 노트북 ~/bags/mission2로 가져옴
```

- **로봇은 출발 칸 중심에, 경기장 중앙(큐브)을 보게 놓습니다.** 출발 돌진과 중앙 좌표(`fsm_center_x_m: 1.70`)가 이 자세를 가정합니다.
- 준비 완료 조건: LiDAR가 3.6 m 경기장 벽을 찾았거나 카메라가 노란 선을 봄, 그리고 그리퍼가 열려 있음. **대회장이 아닌 곳에서는 준비가 끝나지 않는 것이 정상입니다** (경계를 모르면 움직이지 않는다).
- 연습장(벽 1.40 × 1.60 m, 테이프 1.00 × 1.48 m)에서는 `./mission2.sh ready pi@<Pi IP> arena:=practice` (로봇 놓는 법은 [arena_practice.yaml](../../src/mission2/mission2/config/arena_practice.yaml) 맨 위). **대회장에서는 `arena:=practice`를 붙이지 않습니다.**
- 서보 없이 책상에서: `./mission2.sh ready gripper_hardware:=false`
- Pi 쪽 로그: `~/mission_logs/mission2_<시각>.log`

## 4. 문제가 생기면

| 증상 | 확인 |
|---|---|
| Pi가 ping에 응답하지 않음 | Pi 전원·LED, 핫스팟 연결 목록. 연결돼 있는데 안 보이면 Wi-Fi 절전(위 0번) |
| `ready`가 2분 안에 안 끝남 | 출력된 로그 마지막 줄. 임무 2는 경계(벽·노란 선)를 못 찾는 경우가 대부분 |
| `ready`에서 "이전 프로세스가 남아 있습니다" | 다른 임무가 떠 있음. 그 임무의 `stop`을 먼저 |
| `go`가 "실패" | `ready`부터 다시 |

## 규정 관련

- `go` 뒤에는 SSH, 모니터링 등 어떤 통신도 하지 않습니다 (실격). 그래서 `go`는 로봇 상태를 보여 주지 않습니다.
- 시작 신호를 `ready`와 `go`로 나눠 보내도 되는지는 주최 측 확인이 필요합니다.
