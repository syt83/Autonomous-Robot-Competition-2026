# 인지 파트 파이프라인

제29회 창원대 전국 대학생 자율로봇경진대회 출품 로봇의 인지(perception) 모듈 설계 문서. 터틀봇3 기반 플랫폼에서 빨간 큐브(50 mm, 무광 RGB 255,0,0)를 검출하고 접근하여 확보하는 과정을 다룬다.

- 플랫폼: Raspberry Pi 5 (16 GB), OpenCR 1.0, XM430-W210
- 센서: Intel RealSense D435i (컬러 전용), YDLIDAR X4 Pro, ToF, 마이크로스위치
- 가속기: Raspberry Pi AI HAT+ 26 TOPS (Hailo-8)
- 소프트웨어: Ubuntu 24.04, ROS 2 Jazzy


## 문서 구성

| 문서 | 내용 |
|---|---|
| [README.md](/docs/architecture/README.md) | 전체 노드 구성, 선행 조건·제약, 미결정 사항, 일정 (이 문서) |
| [perception.md](/docs/architecture/perception.md) | `cube_detector` 내부 파이프라인, 인터페이스 정의, 바닥 기하 거리 추정 |
| [grasp-sequence.md](/docs/architecture/grasp-sequence.md) | 접근·확보 상태 머신 (`grasp_sequencer`) |
| [mission1_drive/grid-navigation.md](/docs/architecture/mission1_drive/grid-navigation.md) | 임무 1 주행 제안: 가상 400 mm 격자로 중앙 (5,5) 직행, 복귀 (B와 합의 전) |

---

## 1. 노드 구성

![노드 블록도](/docs/images/node-block-diagram.png)

*그림 1. 인지·접근 노드 블록도*

<details>
<summary>한글 다이어그램 (mermaid 텍스트 소스)</summary>

```mermaid
flowchart LR
    camera["RealSense 컬러 640x480"]
    lidar["YDLIDAR X4 Pro"]
    cubeDetector["cube_detector"]
    planner["주행 경로 계획"]
    graspSequencer["grasp_sequencer"]
    gripperIo["gripper_io"]
    twistMux["twist_mux"]
    opencr["OpenCR 모터 제어"]

    camera --> cubeDetector
    lidar --> planner
    cubeDetector -->|"/perception/cube"| planner
    cubeDetector --> graspSequencer
    graspSequencer <--> gripperIo
    planner -->|"평시 주행"| twistMux
    graspSequencer -->|"접근 중 우선권"| twistMux
    twistMux --> opencr
```

</details>

### 센서 역할 분리

경기장 바닥과 장애물이 동일한 회색(RGB 127,127,127)이므로 카메라로는 장애물을 바닥과 구분할 수 없다. 반대로 큐브는 높이 50 mm에 불과해 LiDAR 스캔 평면에 포착되지 않는다. 따라서 두 센서의 역할을 완전히 분리한다.

| 센서 | 담당 | 비고 |
|---|---|---|
| YDLIDAR X4 Pro | 벽, 장애물, 통로 | 스캔 평면 200 mm 미만 설치 필수 |
| RealSense D435i (컬러) | 큐브, 노란 경계선 | 깊이·IMU 스트림 비활성화 |

깊이 스트림을 사용하지 않는 이유는 두 가지다. 첫째, 활성화 시 CPU 부하와 지연이 증가한다. 둘째, 최소 측정 거리(약 10~28 cm) 이내에서는 값이 산출되지 않아 최종 접근 구간에 활용할 수 없다. 해당 구간은 집게 내부 ToF 센서가 담당한다.

### 노드별 책임

| 노드 | 담당자 | 책임 |
|---|---|---|
| `cube_detector` | A | 컬러 프레임에서 큐브를 검출하고 로봇 좌표로 변환 |
| `grasp_sequencer` | A | 접근 및 확보 상태 머신 |
| `gripper_io` | A | ToF·마이크로스위치 입력, 서보 출력 |
| 주행 경로 계획 | B | LiDAR 기반 통로 주행, 9×9 격자 경로 재계획 |
| `twist_mux` | 공용 | 속도 명령 중재 |

`grasp_sequencer`를 주행 로직과 분리한 이유는 접근 구간이 cm 단위 정밀도와 센서 전환(카메라 → ToF)을 요구하는 특수 구간이기 때문이다. 일반 주행 로직에 통합하면 양쪽 모두의 신뢰성이 저하된다.

`gripper_io`는 하드웨어 추상화 계층으로, 이 계층이 분리되어 있어야 `grasp_sequencer`를 실제 하드웨어 없이 검증할 수 있다.

`twist_mux`는 필수 구성 요소다. 인지 노드와 주행 노드가 동시에 `cmd_vel`을 발행하면 로봇이 진동하거나 의도하지 않은 방향으로 주행한다. 평시에는 주행 노드가, 접근 중에는 `grasp_sequencer`가 우선권을 가진다.

### 지연 최소화

카메라 드라이버와 `cube_detector`는 동일 컨테이너의 컴포저블 노드로 구성한다. 프로세스 간 이미지 직렬화와 복사가 제거되어 지연이 감소한다.

---
## 2. 선행 조건 및 제약

### 하드웨어 선행 조건

바닥 기하는 카메라 높이와 기울기가 고정되어 있어야 성립한다. 센서 마운트가 확정되기 전에는 거리 추정 코드를 검증할 수 없으므로, 마운트 사양 확정이 인지 파트 작업의 선행 조건이다.

### 규정에 의한 제약

| 규정 | 설계 영향 |
|---|---|
| 경기장은 로봇·PC 수거 후 공개 | 맵 하드코딩 불가 |
| 공개 후 코드·파라미터 파일 수정 금지 | 현장 튜닝 불가, 사전 동결 필수 |
| 임무 중 외부 통신 금지 | 완전 온보드 동작, 모니터링 불가 |
| 바닥·장애물 동일 회색 | 색상 기반 장애물 검출 불가 |
| 벽·장애물 높이 200 mm | 거리 센서는 200 mm 미만 설치 |
| 상대 센서 방해 부품 금지 | IR 프로젝터, 보조 조명은 사전 문의 필요 |

파라미터 동결 제약이 설계에 미치는 영향이 가장 크다. 수동 조정 대상을 최소화해야 하므로, HSV 범위는 넓게 설정하고 검증 게이트로 걸러내는 구조를 채택한다. 시작 직후 1~2초간 회색 바닥을 기준으로 노출과 화이트밸런스를 보정한 뒤 고정하는 루틴은 실행 중 동작이므로 규정에 저촉되지 않는다. 다만 시작 시점에 벽면만 관측될 가능성이 있으므로 실패 시 기본값으로 폴백하도록 구성한다.

YOLO 모델 로드 실패, ToF 무응답, 카메라 재연결 등의 상황에서도 노드가 종료되지 않고 열화 동작(graceful degradation)하도록 구현한다.

---

## 3. 미결정 사항

| 항목 | 확인 대상 | 기한 |
|---|---|---|
| SLAM 및 점유 격자 사용 허용 범위 | 주최측 | 1주차 |
| IR 프로젝터·보조 조명 허용 여부 | 주최측 | 1주차 |
| 시작 트리거 방식 | 주최측 | 1주차 |
| Ubuntu 24.04에서 Hailo 드라이버 동작 | 자체 검증 | 1주차 |
| Pi(arm64)에서 RealSense 드라이버 동작 ([절차](../guides/camera/pi-realsense-setup.md)) | 자체 검증. 2026-10-22 apt 설치와 약 30 fps 수신 확인 이력이 있고 재측정 예정 | 1주차 |
| YOLO 투입 여부 | HSV 검출률 측정 결과 | 10/22 |

Hailo 환경 검증은 1주차 내에 완료해야 한다. 3주차에 미동작을 확인하면 복구 시간이 확보되지 않는다. 검증 통과 시 YOLO를 주 검출기로, HSV를 폴백으로 운용한다. 미통과 시 HSV 단독으로 운용한다.

---

## 4. 일정

| 기간 | 작업 |
|---|---|
| ~10/12 | 마운트 사양 합의, 지연 측정, 캘리브레이션, HSV 베이스라인, 메시지 정의 확정 |
| ~10/19 | 검증 게이트·시간 필터 단독 동작, 거리 룩업 테이블, `gripper_io` 구현 |
| ~10/26 | `grasp_sequencer` 구현 및 주행 노드 연동, YOLO 투입 여부 결정 |
| ~11/2 | 조명 변화·실패 케이스 시험, 파라미터 동결 |
| 11/3 | 최종 점검 |

경기장 공개 후 코드 수정이 불가하므로 11/2 동결이 실질적인 마감이다.
