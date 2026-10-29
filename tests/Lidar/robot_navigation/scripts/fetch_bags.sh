#!/usr/bin/env bash
# Pi의 주행 녹화(~/bags, mission_recorder가 만듦)를 노트북 ~/bags로 가져오고 가장 최근 녹화를 분석한다.
# 노트북에서 실행한다. 사용: ./fetch_bags.sh <Pi 사용자>@<Pi IP>   예: ./fetch_bags.sh pi@10.129.100.248
# 비밀번호는 ssh가 물어본다. 녹화는 저장소에 넣지 않는다 (용량).
set -e
TARGET="${1:?사용: $0 <사용자>@<Pi IP>}"
PKG_DIR="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p ~/bags
rsync -a "$TARGET":bags/ ~/bags/
source /opt/ros/jazzy/setup.bash
python3 "$PKG_DIR/tools/analyze_bag.py"
