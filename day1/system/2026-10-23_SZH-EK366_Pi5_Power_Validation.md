# Raspberry Pi 5 전원 구성 및 SZH-EK366 검증 기록

> 자율로봇경진대회 하드웨어 / 전원 시스템 점검 기록  
> 기록일: 2026-10-23 (측정: 2026-10-22~23)  
> 상태: **기본 부팅 및 유휴 전원 안정성 확인 / 전체 부하 검증 미완료**

## 1. 목적 및 결론

11.1V LiPo 배터리와 **[SMG] SZH-EK366 5V 5A DC-DC 스텝다운 컨버터**를 이용해 Raspberry Pi 5를 구동하는 전원 구성이 적절한지 확인했다. 기존 외부 USB-C 전원을 기준으로 삼아 배터리 전원 전환 뒤 부팅, Pi 입력 전압, 저전압 감지 및 USB 전류 제한 설정을 비교했다.

**현재 확인된 결론**

- 배터리 → SZH-EK366 → USB-A-to-USB-C 케이블 → Raspberry Pi 5 구성에서 **정상 부팅 및 SSH 접속 성공**.
- 유휴 상태의 Pi 입력 전압은 **5.12416~5.13488V(8회 측정)**로 안정적이었으며, `get_throttled=0x0` 유지.
- 배터리 구동에서는 `usb_max_current_enable=0`으로 확인되어 **USB 주변장치 전체 전류 한도 600mA 설정**이 관찰됨. 이는 **컨버터가 5A를 못 낸다는 증거는 아니며**, 카메라를 사용하기 전 별도 확인이 필요하다.
- **CPU 고부하, AI HAT, D435i 카메라 2대 동시 구동 및 모터 구동 시 전원 안정성은 아직 검증하지 않았다.**

## 2. 실제 전원 구성

### 주요 하드웨어

| 장치 | 모델/규격 | 용도 |
|---|---|---|
| 배터리 | 3S LiPo, 정격 11.1V, 5000mAh, 40C, 딘스(Deans) T형 커넥터 | 공통 전원(완충 시 약 12.6V) |
| 파란색 DC-DC 컨버터 | **SMG SZH-EK366**, 기판에 `HW-688` 표기 | Pi 5용 5V 전원 |
| 빨간색 DC-DC 컨버터 | `LM2596S-5.0` 계열 고정 5V 모듈 | LiDAR 전원 |
| 주 제어 보드 | ROBOTIS OpenCR | 모터/로봇 제어, 배터리 직접 입력 |
| 컴퓨팅 보드 | Raspberry Pi 5 (Ubuntu 24.04.5 LTS) | ROS 및 AI 처리 |
| 예정 주변장치 | RealSense D435i 2개, AI HAT+ 26 TOPS 등 | 아직 동시 부하 시험 전 |

### 개념 배선도

```text
3S LiPo 배터리 (정격 11.1V, 완충 시 약 12.6V)
    |
    +-- [배터리 측 적정 퓨즈 / DC 정격 메인 스위치 필요]
    |
    +-- [11.1V 병렬 분배; 물리적 분배 배선 정격 확인 필요]
           |
           +---> OpenCR 외부 전원 입력 (배터리 전압 직접 입력)
           |
           +---> SZH-EK366 (11.1V -> 약 5V)
           |       \---> USB-A-to-USB-C ---> Raspberry Pi 5
           |
           \---> LM2596S-5.0 (11.1V -> 5V)
                   \---> 5V LiDAR

Raspberry Pi 5 <-- USB 통신 --> OpenCR
```

**주의:** 이는 사용자가 설명한 전기적 연결 구조를 정리한 개념도다. 실제 분배부의 커넥터 암수, 배선 굵기, 퓨즈 장착 여부, 각 보드 입력 극성은 별도로 검사해야 한다. Pi와 OpenCR을 USB로 연결하면 OpenCR LED는 USB 5V만으로 점등할 수 있지만, 이 사실만으로 모터 구동 전원이 충분하다고 판단할 수 없다.

## 3. 테스트 환경

- OS: `Ubuntu 24.04.5 LTS (Noble Numbat)`
- Kernel: `6.8.0-1065-raspi`
- 테스트 위치: Raspberry Pi 5 SSH 터미널(`pi@pi`)
- 전원 비교 조건
  1. 기존 외부 USB-C 전원 공급
  2. 기존 전원을 분리한 뒤 **배터리 + SZH-EK366**으로 전원 공급
- 모터 및 모든 외부 장치에 부하를 동시에 가한 시험은 미실시

일반 계정에서는 `vcgencmd`가 `/dev/vcio` 권한 오류를 냈으나, `sudo`로 정상 동작했다.

```text
Can't open device file: /dev/vcio
/dev/vcio: crw-rw---- root video 10,257
```

따라서 재현할 때는 `sudo vcgencmd ...`를 사용한다. `/dev/vcio`를 임의로 `mknod`로 재생성할 필요는 없다.

## 4. 기준 전원과 배터리 전원의 측정값

실행 명령:

```bash
sudo vcgencmd get_throttled
sudo vcgencmd pmic_read_adc EXT5V_V
sudo vcgencmd get_config usb_max_current_enable
```

| 항목 | 기존 외부 USB-C 전원 | 배터리 + SZH-EK366 |
|---|---:|---:|
| Pi 정상 부팅 및 SSH | 성공 | **성공** |
| PMIC `EXT5V_V` 측정값 | **5.08128000V** | **5.13086000V** |
| `get_throttled` | `0x0` | `0x0` |
| `usb_max_current_enable` | `1` | **`0`** |
| USB 전체 전류 제한의 일반적 의미 | 1.6A 설정 | 600mA 설정 |

**해석:** 배터리 구동 시 유휴 입력 전압이 약 5.13V로 측정되어 기본 전원 공급은 정상이었다. `get_throttled=0x0`은 해당 부팅 이후 감지 가능한 저전압/스로틀링 이력이 없다는 뜻이다. 하지만 이 결과만으로 모듈의 **5A 연속 출력**, 급격한 부하 변화, 케이블 발열 또는 USB 장치 동작을 보증할 수 없다. `usb_max_current_enable`은 **설정 상태를 보여 주는 값**이며 실제 부하에서 충분한 전류가 공급되었다는 측정치는 아니다.

## 5. 배터리 전원 유휴 안정성 시험

테스트 명령:

```bash
for i in {1..12}; do
  sudo vcgencmd pmic_read_adc EXT5V_V
  sudo vcgencmd get_throttled
  sleep 5
done
```

직접 `Ctrl+C`로 중단하여 예정된 12회 중 **8회**를 기록했다.

| 측정 회차 | Raspberry Pi 입력 전압 (V) | 저전압/스로틀링 |
|---:|---:|---|
| 1 | 5.13488 | `0x0` |
| 2 | 5.12952 | `0x0` |
| 3 | 5.12684 | `0x0` |
| 4 | 5.12952 | `0x0` |
| 5 | 5.13220 | `0x0` |
| 6 | 5.12684 | `0x0` |
| 7 | 5.12550 | `0x0` |
| 8 | 5.12416 | `0x0` |

- 최소: **5.12416V**
- 최대: **5.13488V**
- 평균: **5.12868V**
- 최대와 최소의 차이: **0.01072V (10.72mV)**
- 모든 측정에서: **`throttled=0x0`**

**판정: Raspberry Pi 5의 유휴 상태 전원 안정성 시험은 통과.** 매우 작은 전압 변동이 관찰되었으나, 이는 **유휴 시험만의 결과**이므로 최대 부하 특성을 의미하지 않는다.

## 6. 현재 이슈 및 위험 요소

### 6.1 USB 주변장치 공급 전류 제한

배터리 + SZH-EK366 연결 시 `usb_max_current_enable=0`이었다. 일반 USB-A → USB-C 케이블에서 Raspberry Pi 5가 5A 공급 능력을 전력 협상으로 인지하지 못했을 수 있다. 이 경우 USB 포트의 합계 전류 한도가 600mA로 제한될 수 있다.

- RealSense D435i **2대** 및 OpenCR USB 장치를 붙이기 전에 전원 예산을 확인해야 한다.
- 단순히 `usb_max_current_enable=1`로 바꾸는 방식은 **충분한 전원 용량·케이블 정격을 검증하기 전에는 수행하지 않는다.**
- 필요 시 Pi 5에서 적절히 5A로 인식되는 전원 공급장치 또는 **별도 전원 공급형 USB 허브** 등을 검토한다.

### 6.2 배터리 및 분배 배선

- 3S LiPo는 합선 시 고전류 위험이 크므로 **배터리 가까이에 적정 퓨즈**, DC 부하 및 기동전류를 감당하는 스위치, 정격에 맞는 배선과 커넥터가 필요하다.
- 전원 차단 상태에서 **IN+/IN− 및 OUT+/OUT−** 극성을 확인한다.
- USB-C 외부 전원과 컨버터 출력을 Pi의 전원 입력에 **동시에 병렬 인가하지 않는다**.
- 전선이 나사 단자에서 흔들리지 않도록 기계적으로 고정하고 노출 도체는 절연한다.
- LiDAR가 5V 사양인지, LM2596S의 출력 5V가 다른 5V 전원과 중복 연결되어 있지 않은지 확인한다.

### 6.3 OpenCR 및 모터

- OpenCR은 외부 전원 입력에 배터리 전압을 직접 공급하는 구성이나, 실제 연결 단자 및 극성을 확인해야 한다.
- OpenCR LED 점등은 USB를 통한 보드 전원 공급만으로도 발생할 수 있다. **모터 구동 테스트와는 별개**다.
- 사용 예정인 STS3215 계열 모터는 OpenCR/DYNAMIXEL 인터페이스와의 **통신 프로토콜·핀배열 호환성**을 별도 확인해야 한다.

## 7. 남은 검증 순서

- [x] 컨버터 출력 전압이 정상 범위인지 1차 확인 *(정확한 멀티미터 수치는 별도 기록되지 않음)*
- [x] 배터리 + SZH-EK366을 이용한 Raspberry Pi 5 단독 부팅
- [x] 유휴 입력 전압 8회 측정 및 저전압 기록 확인
- [ ] CPU 부하 상태에서 Pi 전압, 온도, 스로틀링 측정
- [ ] AI HAT+ 동작 시 Pi 전압 및 발열 검증
- [ ] RealSense D435i 1대/2대 순차 연결 시 USB 인식·전류 제한 확인
- [ ] OpenCR USB 통신과 모터 기동 시 Pi 전압 강하 확인
- [ ] 배터리 분배부의 퓨즈·스위치·배선 규격, 발열 및 기계적 고정 최종 점검

**권장 시험 순서:** 저부하 단독 → CPU 부하 → AI HAT → 카메라 1대 → 카메라 2대 → 모터 순차 시험. 각 단계에서 이상 발열, 전압 경고, 반복 재부팅, 케이블 이상이 발생하면 전원을 차단하고 원인을 먼저 확인한다.

다음 CPU 부하 시험에 사용할 명령 예시는 아래와 같다. 이 명령은 **아직 실행 완료한 실험이 아니다.**

```bash
(
  pids=""
  trap 'kill $pids 2>/dev/null' EXIT
  for i in 1 2 3 4; do
    yes > /dev/null &
    pids="$pids $!"
  done
  for i in {1..10}; do
    echo "===== sample $i ====="
    sudo vcgencmd pmic_read_adc EXT5V_V
    sudo vcgencmd get_throttled
    sudo vcgencmd measure_temp
    sleep 2
  done
)
```

## 8. 주요 기술 자료

- Raspberry Pi 5 전원 공급 및 USB 전류 제한: https://www.raspberrypi.com/documentation/computers/raspberry-pi.html
- OpenCR 1.0 전원 및 포트 사양: https://emanual.robotis.com/docs/en/parts/controller/opencr10/
- SZH-EK366 제품 사양은 구매한 **[SMG] 5V 5A DC-DC 스텝다운 컨버터 모듈**의 판매 페이지와 라벨을 대조할 것.

---

**요약:** 현재 구성은 Raspberry Pi 5의 *유휴 전원 공급에는 적합한 것으로 관찰*되었다. 그러나 **USB 주변장치 전류 한도와 고부하 전원 품질은 미검증**이다. 모든 시스템이 안정적으로 작동한다는 최종 판단은 후속 시험 이후 내려야 한다.
