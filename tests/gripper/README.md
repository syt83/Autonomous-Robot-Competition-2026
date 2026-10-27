# 그리퍼 서보 열기·닫기 테스트

그리퍼 서보 1개로 열고 닫는 동작만 확인하는 단독 스크립트입니다. ROS 없이 Pi 5에서 실행합니다.
실로봇 검증 전이므로 `src/`가 아니라 `tests/`에 둡니다.

## 하드웨어

SO-ARM 팔로워 집게와 같은 구성입니다. PWM 서보가 아니라 **시리얼 버스 서보**라서 GPIO 핀이 아니라 USB로 명령을 보냅니다.

| 부품 | 내용 |
|---|---|
| 서보 | Feetech STS3215 (모델 번호 777). 위치 0~4095(한 바퀴), 위치·부하를 읽을 수 있다 |
| 드라이버 | USB 버스 서보 어댑터 (CH343, 1a86:55d3) → Pi USB. Pi에서 `/dev/ttyACM*`로 잡힌다 |
| 통신 | 1 Mbps, 서보 ID 6 (2026-10-27 Pi에서 확인) |

`ttyACM0`/`ttyACM1` 번호는 꽂는 순서에 따라 바뀌어서 `config.json`의 `port`는 `/dev/serial/by-id/` 경로를 씁니다. 다른 어댑터면 `--port`로 바꿉니다.

이전 버전은 MG90S(PWM, GPIO18)를 가정했는데 실제 서보와 달라서 움직이지 않았습니다.

## 실행 (Pi에서)

```bash
sudo apt install -y python3-serial   # 최초 1회. pi 사용자가 dialout 그룹이어야 한다
cd tests/gripper
python3 test_gripper.py --watch      # 1) 토크를 끄고 손으로 열고 닫으며 위치를 잰다
python3 test_gripper.py              # 2) config.json에 위치를 넣은 뒤 계획 확인 (서보 안 움직임)
python3 test_gripper.py --execute    # 3) 실제 동작
```

동작: (열기 → 대기 → 닫기 → 대기) × `cycles`회 → 열린 상태로 복귀 → 토크 끄기. Ctrl+C로도 토크가 꺼집니다.
닫을 때마다 멈춘 위치를 보고 큐브가 끼었는지(`잡음`) 끝까지 닫혔는지(`빈손`) 출력합니다.

## 설정 (`config.json`)

| 키 | 뜻 |
|---|---|
| `open_position`, `close_position` | 열림·닫힘 위치(0~4095). 둘이 같으면 움직이지 않는다. 2026-10-27 `--watch`로 잰 값: 활짝 열림 2637, 닫힘 1756, 큐브를 끼우고 닫음 2105. 양 끝에서 조금 안쪽인 2600 / 1770을 쓴다 |
| `speed`, `acceleration` | 이동 속도(단계/초)와 가속. 0이면 최대 |
| `torque_limit` | 최대 토크(0~1000). 큐브와 기구를 누르는 힘. 너무 높으면 기구·서보에 무리 |
| `grasp_margin` | 닫힘 위치보다 이만큼 이상 덜 닫히고 멈추면 무언가를 잡은 것으로 본다. 큐브는 약 335 덜 닫혀서 150으로 둔다 |
| `move_timeout_s` | 이 시간 안에 멈추지 않으면 그 자리 위치를 결과로 쓴다 |

전체 파이프라인의 `gripper_node`는 같은 값을 `tests/camera/config/gripper.yaml`에서 읽습니다. 위치를 바꾸면 두 파일을 같이 고칩니다.

## 처음 돌릴 때 주의

- 닫힘 위치는 기구가 끝에 닿기 직전으로 잡습니다. 끝에 걸려 서보가 계속 힘을 주면 과열됩니다. 이상한 소리가 나면 즉시 Ctrl+C.
- 처음에는 `torque_limit`을 낮게(예: 300) 두고 올려 갑니다.
