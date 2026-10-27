#!/usr/bin/env bash
# Pi 최초 설정 (한 번만). Pi에서 직접 실행한다. sudo 비밀번호를 물을 수 있다.
#  - 그리퍼 서보용 gpiozero, lgpio 설치
#  - pi 사용자가 sudo 없이 GPIO(/dev/gpiochip*)를 쓰도록 gpio 그룹과 udev 규칙 추가
#  - 카메라(/dev/video*) 접근을 위해 video 그룹 추가
# 적용 후 재부팅하거나 다시 로그인해야 그룹이 반영된다.
set -e
sudo apt update
sudo apt install -y python3-gpiozero python3-lgpio ros-jazzy-twist-mux
sudo groupadd -f gpio
sudo usermod -aG gpio,video "$USER"
echo 'SUBSYSTEM=="gpio", KERNEL=="gpiochip*", GROUP="gpio", MODE="0660"' | sudo tee /etc/udev/rules.d/90-gpio.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
echo "완료. 재부팅(sudo reboot)하거나 다시 로그인한다."
echo "되돌리기: sudo rm /etc/udev/rules.d/90-gpio.rules && sudo gpasswd -d $USER gpio"
