# 터틀봇3 결선 회로도 v0.2

2026-10-12 / 부품 선정·조립 검토용 초안. `TB3_Robot.kicad_pro`를 KiCad 7 이상에서 열고 회로도 편집기로 이동합니다. ZIP은 전체를 같은 폴더에 풀어야 하며, `Robot.kicad_sym`과 `sym-lib-table`도 함께 유지합니다.

## 회로도 바로 보기

[전체 회로도 PDF — A3 가로 5장](schematics.pdf)

아래 이미지는 동일한 KiCad 원본에서 출력한 PDF의 시트별 미리보기입니다. 핀 번호와 상세 배선은 이미지를 클릭하여 확대하거나 PDF에서 확인하세요. 미정 부품이 남아 있는 조립 검토용 초안입니다.

### 1. 배터리와 전원 분배

![배터리, 보호 모듈, OpenCR 및 Pi 전원 결선](previews/01_power.png)

### 2. 주행 모터와 그리퍼 예약 영역

![주행 모터 TTL 결선과 미정 그리퍼 예약 영역](previews/02_drive_gripper.png)

### 3. USB·PCIe·팬

![Pi와 OpenCR, D435i, LiDAR, AI HAT 및 팬 연결](previews/03_usb_pcie_fan.png)

### 4. GPIO와 AI HAT+ 26 TOPS

![Pi 5 및 AI HAT+ 26 TOPS의 40핀 헤더 접점](previews/04_gpio_hat.png)

### 5. ToF와 마이크로스위치

![ToF I2C 연결안과 GPIO17 큐브 확인 스위치](previews/05_tof_switch.png)

## 반영 기준

- 저장소 `hardware/design-baseline.md`, `docs/architecture/README.md`, `docs/architecture/grasp-sequence.md`.
- 사용자 제공 `팀 오디세이 구매 링크.hwpx` 및 운영비 지급 요청서의 부품·수량 항목. 사용자가 두 문서를 최종 구매 목록으로 확정했습니다. 목록에 기재된 모델·부품을 설계 기준으로 적용하며, 실제 수령·성능 검증 여부는 별도입니다.
- 사용자 확정사항: **최종 구매 문서 기준 확정**, **AI HAT+ 26 TOPS / Hailo-8**. 그리퍼는 최종 구매 목록에 없으므로 앞서 지정한 미정 상태를 유지합니다.
- 저장소 기준 커밋: `0a90eec`. 기존 설계 문서의 MG90S급 서보·13 TOPS 가정은 최종 구매 목록과 다릅니다. 기존 문서는 수정하지 않았고 차이는 이 프로젝트에 기록합니다.

회로도는 보드 내부 회로를 생략한 조립 결선도입니다. `J14.2`, `GPIO.11` 등은 보드의 커넥터·물리 접점이며 칩 핀 번호가 아닙니다. 모든 전역 라벨은 시트 사이에서 연결됩니다. U3A–E는 Pi 5 한 대, U4A–B는 AI HAT+ 26 TOPS 한 대를 나누어 표시합니다.

## 시트와 변경 내용

| 시트 | 내용 | v0.1 대비 변경 |
|---|---|---|
| 1 `TB3_Robot.kicad_sch` | 배터리, 보호, OpenCR·Pi 전원 | 미정 그리퍼에 연결되던 F3·Waveshare 배터리 분기를 제거하고 미정 영역을 표시 |
| 2 `02_drive_gripper.kicad_sch` | 주행 모터·그리퍼 예약 공간 | STS3215·Waveshare 전용 결선을 제거; 그리퍼 구동부 선정 후 추가 |
| 3 `03_usb_pcie_fan.kicad_sch` | USB, PCIe, 팬 | LiDAR를 YDLIDAR X4 Pro로 명시; USB2B를 미사용으로 표시; AI HAT+ 26 TOPS 확정 표기 |
| 4 `04_gpio_hat.kicad_sch` | Pi·AI HAT 40핀 접점 | Waveshare H4 점퍼 제거; ToF·스위치 신호명과 AI HAT+ 26 TOPS 장착 조건 표시 |
| 5 `05_tof_switch.kicad_sch` | ToF·큐브 확인 스위치 | 3.3V I²C ToF 연결안, GPIO17 스위치, 10kΩ 풀업 추가 |

F3·U2·M3 참조번호는 기존 부품 제거로 비어 있습니다. 전원·주행 모터·카메라·팬·PCIe·LiDAR USB의 기존 결선은 유지합니다. Pi USB2B 네 접점은 현재 미사용이며 그리퍼 인터페이스를 정한 후 재배정할 수 있습니다.

## ToF·마이크로스위치 연결안

ToF 모델은 문서와 구매 목록 모두에 지정되지 않았습니다. **3.3V 전원 및 3.3V I²C 신호에 호환되는 완성 모듈**을 선정한다는 조건으로 배선을 제안합니다. U10의 `VIN/GND/SDA/SCL/XSHUT/INT`는 기능명이며 특정 제품의 물리 핀 번호가 아닙니다. 센서 칩 자체에 그대로 적용하지 않습니다.

| Pi 5 물리 핀 | BCM/기능 | 연결 |
|---|---|---|
| 1 | 3.3V | ToF 모듈 VIN, R1 10kΩ 풀업 한쪽 |
| 3 | GPIO2 / SDA | ToF SDA |
| 5 | GPIO3 / SCL | ToF SCL |
| 9 | GND | ToF GND, SW2 COM |
| 11 | GPIO17 | SW2 NO, R1 풀업 다른 쪽 |

- SW2는 무전압 접점입니다. 눌림=LOW, 해제=HIGH이고 NC 접점은 연결하지 않습니다. 실제 스위치에서 COM·NO를 확인합니다.
- `gripper_io`에서 GPIO17을 입력으로 설정하고 소프트웨어 디바운싱을 적용해야 합니다. 센서 단선은 미눌림으로 읽히며, 이 배선은 별도의 단선 진단 기능을 제공하지 않습니다.
- ToF의 XSHUT·INT는 사용하지 않습니다. 선정 모듈의 기본 바이어스로 정상 동작하는지 확인해야 하며, bare IC 입력을 부동 상태로 두라는 의미가 아닙니다.
- 선정 모듈의 전원 전류, I²C 주소, 풀업 전압·저항을 확인합니다. I²C 풀업은 Pi·모듈에 이미 있는 저항을 확인한 뒤 결정하므로 추가 저항을 임의로 넣지 않았습니다.
- AI HAT을 장착한 상태에서 적절한 스태킹 연장 헤더·브레이크아웃으로 GPIO를 꺼냅니다. AI HAT+ 26 TOPS의 GPIO 사용 여부, 커넥터 높이·배선 접근성·기구 간섭을 확인해야 합니다.
- GPIO 신호에는 5V·배터리 전압을 인가하지 않습니다. ToF는 문서의 40mm 근처에서 실제 검출 성능을 검증합니다. 40mm·0.5초 등의 임계값은 소프트웨어 설정값이며 회로가 고정하지 않습니다.

## AI HAT 확정 모델

최종 구매 문서와 사용자 확인에 따라 **Raspberry Pi AI HAT+ 26 TOPS / Hailo-8**로 확정했습니다. U4의 PCIe 시트와 GPIO 시트 모두 같은 확정 모델을 표시합니다.

제조사 설치 안내에 따라 공급된 PCIe FFC와 GPIO 스태킹 헤더를 모두 사용합니다. U4는 커넥터 접점의 추상 표현이며 모든 GPIO를 HAT 내부에서 사용한다는 뜻이 아닙니다. AI HAT+ 26 TOPS의 실제 소비전력을 포함해 Pi 전원 용량·방열·USB 부하를 검증합니다. 가격은 배선 설계값에 포함하지 않았습니다.

제조사 자료: [AI HAT 설치 안내](https://www.raspberrypi.com/documentation/accessories/ai-hat-plus.html). 최종 구매 품목: [AI HAT+ 26 TOPS](https://www.devicemart.co.kr/goods/view?no=15583914).

## 구매 문서와 회로의 관계

| 구매 항목 | 수량 정보 | 반영 |
|---|---|---|
| 11.1V 5000mAh 40C LiPo / 딘스 잭 | 지급 요청서에 기재 | BT1, 3S 전원 초안 유지; 실물 극성·제조사 보호 조건 확인 |
| AI HAT+ 26 TOPS | 문서에 기재 | AI HAT+ 26 TOPS / Hailo-8로 확정 |
| D435i | 문서에 기재 | U7, 컬러 인지용; 깊이·IMU 비활성화는 소프트웨어에서 구현 |
| Pi 5 액티브 쿨러 | 문서에 기재 | U8, Pi 전용 FAN 커넥터 |
| S12C USB 2.0 A–C 0.2m | 2개 | 현재 예비품. 그리퍼 USB 인터페이스 확정 후 데이터 지원 여부 확인하여 배정 |
| Coms Micro 5핀 10cm | 2개 | OpenCR용 1개, 나머지 예비; 배치 시 길이·장력·통신 확인 |
| TB3 와플플레이트 IPL-01 | 8ea 표기 | 기구 부품, 전기 결선 없음 |
| TB3 PCB 서포트 IBB-01 | 12ea 표기 | 기구 부품, 전기 결선 없음 |
| 큰2단브라켓 SPL-2b3(K) | 5개 | 기구 부품, 전기 결선 없음 |
| TB3 볼캐스터 A01 | 1ea 표기 | 기구 부품, 전기 결선 없음 |

수량은 지급 요청서 표기를 옮긴 것으로 포장 단위와 주문 수량의 관계는 확인이 필요합니다. Pi 5·OpenCR·주행 모터·YDLIDAR는 저장소 플랫폼 구성에 근거한 항목이며 이번 구매 문서에 없다고 새 구매를 확정하지 않았습니다.

추가 확보·선정이 필요한 항목은 D435i용 USB 3.x A–C 케이블, ToF 모듈, 마이크로스위치, R1 10kΩ, GPIO 확장 부품, 그리퍼 및 드라이버·전원, 배터리 보호 모듈·셀 감시, Pi용 USB-PD 공급 모듈·5A 케이블, 퓨즈·DC 스위치·분배부·전선입니다. S12C USB 2.0 케이블은 D435i용 USB 3.x 케이블을 대신하는 것으로 지정하지 않습니다.

구매 링크: [S12C](https://www.devicemart.co.kr/goods/view?no=11994175), [Micro 5핀](https://www.devicemart.co.kr/goods/view?no=15817015), [쿨러](https://www.devicemart.co.kr/goods/view?no=15276241), [AI HAT+ 26 TOPS](https://www.devicemart.co.kr/goods/view?no=15583914), [D435i](https://www.devicemart.co.kr/goods/view?no=13017225).

## 유지한 전원 설계와 미확정 조건

배터리 + → F1 → SW1 → U5 저전압 보호 → OpenCR·Pi 분기입니다. 그리퍼 분기는 현재 없으며 모델 선정 후 독립적인 보호·전원·리턴을 설계합니다.

- U5는 3S LiPo 보호 모듈 선정 전 기능 블록입니다. 전체 전압 감시만으로 셀별 보호가 완성되지 않으며 밸런스 단자의 셀 감시·제조사 컷오프 조건이 필요합니다.
- U6는 배터리 입력 범위에서 5.1V·5A 연속 출력 및 Pi 5의 5V·5A USB-PD 공급을 지원하는 **공급기** 선정 조건입니다. PD 트리거·수신 보드는 공급기를 대체하지 않습니다. 5A 대응 케이블·방열·과도응답을 확인합니다.
- 비절연 전원 모듈·공통 접지 구성을 가정합니다. 모터의 큰 리턴 전류는 전원 분배부로 별도 배선하고 USB 접지선을 전원 리턴으로 쓰지 않습니다.
- F1 10A, F2 7.5A, F4 입력측 5A는 기존 후보값이며 확정 정격이 아닙니다. 선정 부품의 기동·스톨 전류, 배선 허용전류, 퓨즈 시간-전류 특성, 커넥터·스위치 정격으로 재선정합니다.
- 기존 OpenCR 5V 보조 출력을 Pi 전원으로 사용하지 않습니다. Pi 내부 전원 레일은 이 결선도에서 생략했습니다.
- Pi USB·팬 공유 한도는 5A 공급기 인식 시 1.6A, 기본 공급 조건에서는 0.6A입니다. 카메라·LiDAR·OpenCR·팬의 합계 전류와 HAT 포함 시스템 전류를 각각 측정합니다. 필요하면 같은 배터리의 별도 5V 분기로 구동하는 역급전 방지 USB3 허브를 추가합니다.
- SW1을 끄기 전 Pi 종료가 필요합니다. SW1이 비상정지 장치로 검증됐다는 뜻은 아닙니다.

OpenCR J14는 Rev H의 접점 1=GND, 2=배터리 +를 유지했습니다. 주행 모터는 XM430-W210-T / TTL 가정을 유지하므로 실제 모델·리비전을 확인합니다. J15/J16 및 모터의 접점 1=GND, 2=VDD, 3=DATA입니다. LiDAR는 X4 Pro로 명시했지만 U9는 USB 어댑터의 호스트측 A 플러그 접점만 표현하며 센서 자체 핀맵·리비전은 확정하지 않았습니다.

## 대회 규정과 검증 범위

규정 정리 PDF는 규정(안)입니다. 이번 수정은 로봇 내부 유선 연결이며 경기 중 외부 통신·코드 변경을 전제로 하지 않습니다. D435i는 컬러 전용 운영으로 IR 프로젝터를 비활성화하고, ToF의 방사·상대 센서 간섭 허용 여부는 기존 문서처럼 주최측 확인이 필요합니다. 확정한 AI HAT+ 26 TOPS를 제출 전에 장착하고 임무 간 부품 탈착 없이 사용합니다. 크기·무게·센서 높이는 별도 실측이 필요합니다.

KiCad 로딩·5장 PDF 출력·XML 넷리스트 검증 결과는 `VALIDATION_KO.md`에 기록합니다. 실제 배선·통전·USB-PD 협상·센서 성능·그리퍼 동작은 검증하지 않았습니다. 부품 선정과 실물 확인 전에는 조립 완료 설계로 취급하지 않습니다.

전기 자료: [OpenCR](https://docs.robotis.com/docs/parts/controller/opencr10/), [XM430](https://emanual.robotis.com/docs/en/dxl/x/xm430-w210/), [Pi 전원·GPIO·팬](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html), [Pi PCIe 규격](https://datasheets.raspberrypi.com/pcie/pcie-connector-standard.pdf), [3.3V 호환 ToF 모듈의 참고 사례](https://www.pololu.com/product/2490/resources). 참고 사례는 U10 모델을 선정했다는 의미가 아닙니다.

사용 에이전트: OpenAI Codex / GPT-6. 원본 KiCad 및 구매·지급 문서는 수정하지 않았고, 지급 요청서와 개인정보는 결과물에 포함하지 않았습니다.
