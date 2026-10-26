# 빨간 큐브 인지 결과. cube_node가 카메라 프레임마다 발행한다 (/perception/cube).
# docs/architecture/perception.md "인터페이스 정의"를 따른다.
# header.stamp는 처리 시각이 아니라 카메라 캡처 시각이다. frame_id는 base_link다.

uint8 NONE=0        # 큐브 없음
uint8 TRACKING=1    # 최근 5프레임 중 3프레임 이상 같은 자리에서 보임
uint8 OCCLUDED=2    # 확정 뒤 놓쳤음. 1.5초 동안 마지막 위치를 유지
uint8 IN_GRIPPER=3  # 그리퍼 안에 있음

uint8 SOURCE_HSV=1
uint8 SOURCE_YOLO=2

std_msgs/Header header
uint8 state
float32 x             # base_link 전방 (m)
float32 y             # base_link 좌측 (m)
float32 distance      # (m)
float32 bearing       # (rad), 왼쪽 +
float32 confidence    # 0.0~1.0
uint8 source          # 비트 1=HSV, 2=YOLO
uint8 frames_tracked  # 연속으로 확정된 프레임 수
