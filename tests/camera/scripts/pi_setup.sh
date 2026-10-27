#!/usr/bin/env bash
# Pi 최초 설정 (한 번만). Pi에서 직접 실행한다. sudo 비밀번호를 물을 수 있다.
#  - 그리퍼 서보(Feetech STS3215, USB 어댑터)용 pyserial, twist_mux 설치
#  - (예전 PWM 서보용) gpiozero, lgpio와 GPIO 권한. 지금 그리퍼에는 필요 없지만 그대로 둔다
#  - USB 시리얼(/dev/ttyACM*) 접근을 위해 dialout 그룹 추가
#  - 카메라(/dev/video*) 접근을 위해 video 그룹 추가
# 적용 후 재부팅하거나 다시 로그인해야 그룹이 반영된다.
set -e
sudo apt update
sudo apt install -y python3-serial python3-gpiozero python3-lgpio ros-jazzy-twist-mux
sudo groupadd -f gpio
sudo usermod -aG gpio,video,dialout "$USER"
echo 'SUBSYSTEM=="gpio", KERNEL=="gpiochip*", GROUP="gpio", MODE="0660"' | sudo tee /etc/udev/rules.d/90-gpio.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
echo "완료. 재부팅(sudo reboot)하거나 다시 로그인한다."
echo "되돌리기: sudo rm /etc/udev/rules.d/90-gpio.rules && sudo gpasswd -d $USER gpio"
