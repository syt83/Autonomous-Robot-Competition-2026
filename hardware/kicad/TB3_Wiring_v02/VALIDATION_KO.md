# v0.2 검증 기록

검증일: 2026-10-12. 도구: KiCad CLI 7.0.11, Python 3 표준 라이브러리, Poppler PDF 출력 확인. KiCad 실행 환경은 `/tmp`에 구성했으며 프로젝트에는 실행 바이너리를 포함하지 않았습니다.

사용자가 최종 구매 목록을 확정한 뒤 U4를 AI HAT+ 26 TOPS / Hailo-8로 갱신하고 PDF·넷리스트를 다시 출력했습니다. 전기 연결은 이전 v0.2와 동일하며 배선 검사를 재실행했습니다.

## 결과

| 검증 | 결과 |
|---|---|
| KiCad 회로도 파싱·계층 시트 로딩 | 성공, 5개 시트 |
| PDF 출력 | 성공, A3 가로 5장 |
| XML 넷리스트 출력 | 성공, 부품 18개·접점 208개 |
| 배터리 보호 체인·OpenCR·Pi 전원 결선 | 넷리스트 검사 통과 |
| 주행 모터 TTL·OpenCR USB·LiDAR USB | 넷리스트 검사 통과 |
| D435i USB 9접점·팬 4접점 | 넷리스트 검사 통과 |
| PCIe 16접점·GPIO 40접점 | 넷리스트 검사 통과 |
| ToF 전원·I²C·스위치·풀업 | 넷리스트 검사 통과 |
| 미사용 USB2B·선택 입력의 미연결 | 넷리스트 검사 통과 |
| 배터리·전원·접지·센서 신호의 의도하지 않은 합선 | 검사 대상 넷 간 합선 없음 |
| 기존 v0.1과의 연결 비교 | 그리퍼 제거·USB2B 해제를 제외한 기존 193접점의 연결 관계 유지 |
| 핀 인덱스 CSV | 최종 v0.2 넷리스트에서 재생성 |
| PDF 화면 확인 | 전원·모터·USB/PCIe·GPIO·센서 시트 배치 확인, 하위 시트가 표제란과 겹치지 않도록 조정 |

검증 스크립트 출력:

```text
PASS: baseline connectivity preserved for 193 retained pins
PASS: 108 wiring checks; 5 sheets; 18 components; 208 pins
```

넷리스트의 연결 비교는 보드 내부 회로를 검증하지 않습니다. 예를 들어 Pi의 USB VBUS·헤더 5V·PCIe 5V 및 접지 내부 연결은 회로도에서 생략되어 있으며, 개별 기능 블록의 결선으로 읽어야 합니다. U4는 HAT 내부가 아닌 커넥터 접점 표현입니다.

## 재검증 방법

프로젝트 폴더에서 KiCad CLI가 설치된 환경으로 실행합니다.

```bash
kicad-cli sch export pdf -o /tmp/TB3_Wiring_v02.pdf TB3_Robot.kicad_sch
kicad-cli sch export netlist --format kicadxml -o /tmp/TB3_Wiring_v02.net.xml TB3_Robot.kicad_sch
python3 validate_netlist.py /tmp/TB3_Wiring_v02.net.xml
```

원본 v0.1 XML 넷리스트가 있으면 `--baseline 원본.xml`을 추가하여 기존 결선 유지 여부를 검사할 수 있습니다. `--csv Pin_Net_Index.csv`를 추가하면 핀 인덱스를 재생성합니다. 납품 ZIP에는 회로도 PDF와 v0.2 XML 넷리스트를 함께 포함했습니다. GitHub에서 바로 볼 수 있도록 `schematics.pdf`와 `previews/`의 시트별 PNG도 저장소에 포함합니다. 출력 XML과 전달용 ZIP은 저장소 밖에서 생성했습니다.

GitHub 미리보기는 같은 KiCad 원본에서 PDF를 다시 출력한 뒤 Poppler로 150dpi PNG 5장을 생성한 결과입니다. PDF 5장과 README 상대 경로를 확인했으며, 회로의 전기 연결은 변경하지 않았습니다.

## 검증하지 않은 항목

- 전체 ERC: 사용한 KiCad 7 CLI는 `sch erc` 기능을 제공하지 않아 실행하지 않았습니다. 커넥터 중심의 passive 심볼을 사용하는 도면이므로 넷리스트 검사도 전압·전류 적합성에 대한 ERC를 대체하지 않습니다.
- 전원 모듈·배터리 보호·퓨즈 최종 선정, 실물 커넥터 극성·리비전.
- 실제 통전, USB-PD 협상, 부하 전류·전압 강하·발열·배터리 용량 시험.
- ToF 실물 핀맵·I²C 주소·풀업·40mm 검출 성능, 스위치 디바운싱·구동 소프트웨어.
- 미정 그리퍼의 전원·드라이버·제어 방식 및 AI HAT+ 26 TOPS의 GPIO 점유·기구 접근성.
- Ubuntu 24.04 / ROS 2 Jazzy에서 Hailo-8의 드라이버·추론 동작.
- 로봇 치수·무게·센서 높이 실측, 확정 대회 규정과 주최측 센서 허용 확인.

이 결과는 편집 가능한 결선 초안의 로딩·연결 검증 결과이며 완성 로봇의 동작 검증 결과가 아닙니다.
