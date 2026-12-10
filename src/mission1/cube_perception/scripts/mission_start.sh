#!/usr/bin/env bash
# 주행 노드와 큐브 접근 노드에 출발 신호를 보내고, 진행 상태(출발 → 탐색중 → 발견 → 잡음 → 돌아감 → 도착)를 보여준다.
# 로봇을 출발 위치에 놓고 실행한다. 상태를 안 보려면: mission_start.sh --quiet
# Ctrl+C는 상태 화면만 닫는다. 로봇을 멈추려면 mission_stop.sh
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # ROS 통신은 Pi 안에서만. 기본(SUBNET)이면 Wi-Fi가 다시 붙을 때 센서 데이터가 6~9초 끊겼다 (2026-11-12 시험)
source /opt/ros/jazzy/setup.bash
here="$(cd "$(dirname "$0")" && pwd)"

watch_pid=
if [ "$1" != "--quiet" ]; then
    python3 "$here/mission_watch.py" &
    watch_pid=$!
    sleep 1.5   # /rosout 구독이 연결된 뒤 출발해야 "출발"을 놓치지 않는다
fi

if ! python3 "$here/mission_go.py" on; then
    if [ -n "$watch_pid" ]; then
        kill "$watch_pid"
    fi
    exit 1
fi

if [ -n "$watch_pid" ]; then
    wait "$watch_pid"
fi
