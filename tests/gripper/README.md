# 그리퍼 서보 열기·닫기 테스트

MG90S 서보 1개로 그리퍼를 열고 닫는 동작만 확인하는 단독 스크립트입니다. ROS 없이 Pi 5에서 실행합니다.
실로봇 검증 전이므로 `src/`가 아니라 `tests/`에 둡니다.

## 배선 (저장소 배선도에는 그리퍼 신호핀이 아직 없음 — 아래는 기본 가정)

| 서보선 | 연결 |
|--------|------|
| 주황/노랑 (신호) | Pi GPIO18 (물리 12번 핀). 다른 핀이면 `config.json`의 `gpio_pin` 또는 `--pin` |
| 빨강 (전원) | **별도 5V 전원** (Pi 5V 핀 사용 금지: 부하 시 Pi 전압 강하·재부팅 위험) |
| 갈색 (GND) | 서보 전원 GND와 Pi GND를 공통으로 연결 |

## 실행 (Pi에서)

```bash
sudo apt install -y python3-gpiozero python3-lgpio   # 최초 1회
cd tests/gripper
python3 test_gripper.py              # 계획만 출력 (서보 안 움직임)
python3 test_gripper.py --execute    # 실제 동작
```

동작: 시작각 → (열기 → 대기 → 닫기 → 대기) × `cycles`회 → 열린 상태로 복귀 → PWM 해제. Ctrl+C로도 PWM이 해제됩니다.

## 처음 돌릴 때 주의

- `open_angle`/`close_angle` 기본값(120/60)은 임시값입니다. **그리퍼를 기구에 물리기 전, 서보 혼만 단 상태로** 먼저 돌려 방향을 확인하고, 기구 한계에 닿지 않는 각도로 `config.json`을 조정하세요. 모터가 끝에 걸려 윙 소리가 나면 즉시 Ctrl+C.
- 서보가 떨리면 소프트웨어 PWM 지터입니다. 테스트에는 충분하며, 최종 코드에서 필요하면 하드웨어 PWM(GPIO12/13/18/19)으로 바꿉니다.
- `min_pulse_ms`/`max_pulse_ms`(0.5/2.4)는 MG90S 일반값이며 개체마다 다를 수 있습니다.
