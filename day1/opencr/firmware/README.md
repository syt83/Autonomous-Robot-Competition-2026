# OpenCR 공식 펌웨어 기록

기록일: 2026-10-22

사용자 확인 이력: `~/opencr_firmware_ros2/opencr_update/`에서 `sudo ./update.sh /dev/ttyACM0 waffle.opencr` 업로드 성공. 로그 모델 waffle, 버전 V230127R1, flash_write·CRC Check·Download 성공. 이후 burger로 바꿨는지는 미확인이다. 최종 펌웨어 모델과 실제 바퀴 기하 설정 일치를 확인해야 한다.

실제 로컬 파일 확인:

- 원본: `~/opencr_firmware_ros2/opencr_update/waffle.opencr`
- 크기: 139980 bytes (약 137 KiB)
- SHA256: `99153fd9533ebe9c7b6ab3f4150ad60096fd0eacac72f7c20fabc658735090ad`

이 해시는 현재 로컬 파일의 해시다. 당시 업로드 파일과 동일한지 입증할 당시 해시는 없다. V230127R1은 사용자 제공 업로드 로그의 버전이며 바이너리에서 별도로 추출하지 않았다.

제조사 공식 펌웨어로 전달받았으며 직접 작성한 .ino가 아니다. 로컬 README.md는 업로드·바이너리 생성 사용법만 제공한다. 로컬 폴더에서 LICENSE와 다운로드 출처 URL을 확인하지 못했다. 따라서 바이너리와 업로더를 재배포하지 않는다. 추가 확인: 실제 다운로드 URL·릴리스/커밋·적용 라이선스·재배포 조건·공식 배포물과의 해시 일치. 업로드 명령은 이력이며 이번 작업에서 재실행하지 않았다.
