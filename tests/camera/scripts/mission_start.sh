#!/usr/bin/env bash
# 주행 노드와 큐브 접근 노드에 출발 신호를 보내고, 진행 상태(출발 → 목표 발견 → 접근 → 잡음 → 복귀 → 도착)를 보여준다.
# 로봇을 출발 위치에 놓고 실행한다. 상태를 안 보려면: mission_start.sh --quiet
# Ctrl+C는 상태 화면만 닫는다. 로봇을 멈추려면 mission_stop.sh
set -e
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
here="$(cd "$(dirname "$0")" && pwd)"

watch_pid=
if [ "$1" != "--quiet" ]; then
    python3 "$here/mission_watch.py" &
    watch_pid=$!
    sleep 1.5   # /rosout 구독이 연결된 뒤 출발해야 "출발"을 놓치지 않는다
fi

call() {
    if ! out=$(ros2 service call "$1" std_srvs/srv/SetBool "{data: true}" 2>&1); then
        echo "$1 호출 실패:"; echo "$out"
        [ -n "$watch_pid" ] && kill "$watch_pid"
        exit 1
    fi
    echo "$out" | grep -q "success=True" || { echo "$1 응답:"; echo "$out" | tail -2; }
}
call /approach_node/enable
call /drive_node/enable

[ -n "$watch_pid" ] && wait "$watch_pid"
