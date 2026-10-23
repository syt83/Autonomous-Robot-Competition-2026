# D435i 컬러 구동과 Pi 내부 측정

기록일: 2026-10-22

사용자 확인 이력: Pi apt `ros-jazzy-realsense2-camera`, `ros-jazzy-realsense2-description` 설치 성공. RealSense ROS 4.58.4, librealsense 2.58.4, D435i FW 5.15.1.55. `lsusb -t` 5000M, 드라이버 USB type 3.2. RGB8 640×480 30fps 실행 성공. 깊이·적외선·자이로·가속도 스트림은 비활성화했다.

노드 `/camera/camera`, 영상 `/camera/camera/color/image_raw`, 내부 파라미터 `/camera/camera/color/camera_info`.

| 내부 파라미터 | 값 |
|---|---|
| fx | 608.59033203125 |
| fy | 608.5191650390625 |
| cx | 327.10174560546875 |
| cy | 240.57887268066406 |

Pi 내부 약 10초 구독에서 301 프레임, 29.99 fps, 평균 수신 지연 37.9 ms 확인 이력이 있다. 지연은 Pi node clock과 메시지 header.stamp 차이며 촬영부터 화면 표시까지 총지연이 아니다. 이번 재작성 측정 코드로 얻은 결과가 아니다.

Pi에서 수동 재현(이번 정리에서는 실행하지 않음):

```bash
bash day1/camera/launch_color.sh
# 별도 Pi 터미널에서 노드 준비 후:
bash day1/camera/apply_runtime.sh
source /opt/ros/jazzy/setup.bash
python3 day1/camera/measure.py
```

`measure.json`에 토픽·측정 시간·첫 프레임 제한 시간을 분리했다. sensor_data QoS를 사용하며 첫 프레임부터 수신 구간의 `(프레임 수-1)/(마지막-첫 수신 monotonic 시각)`을 fps로 계산한다. 평균 지연은 모든 수신 메시지의 node clock–header.stamp 차다. Pi 내부에서 같은 시간 기준으로 측정해야 한다. 무수신·한 프레임은 fps를 계산할 수 없다. 자동 합격 판정은 없다.

`config_file`의 `depth_module.emitter_enabled`, `rgb_camera.enable_auto_white_balance`는 unsupported 경고로 무시됐다. 노드 실행 후 런타임 set/get은 성공하여 각각 0, false, 그리고 auto_exposure=false를 확인했다. 재시작마다 다시 적용해야 하며 영구 적용 완료가 아니다. 프로젝터 실제 발광 여부는 독립 측정하지 않았다. 고정 노출·게인·화이트밸런스 수치는 미정이다. 새 스크립트의 실물 재실행도 미확인이다.

노트북 로컬 터미널에서:

```bash
source /opt/ros/jazzy/setup.bash
QT_QPA_PLATFORM=xcb ros2 run rqt_image_view rqt_image_view
```

`/camera/camera/color/image_raw` 선택 후 표시 성공 이력이 있으나 체감 지연이 컸다. compressed 토픽은 미확인이고 압축 전송 설치·검증을 완료하지 않았다. 이 영상 모니터링은 경기 중 사용을 전제로 하지 않는다.
