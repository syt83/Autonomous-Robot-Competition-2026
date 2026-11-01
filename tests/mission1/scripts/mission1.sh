#!/usr/bin/env bash
# 임무 1 실행. 노트북에서 실행하면 ssh로 Pi에 명령을 보낸다.
#   ./mission1.sh ready pi@<Pi IP>   파이프라인을 띄우고 출발 신호를 기다린다. 로봇은 움직이지 않는다
#   ./mission1.sh ready mini         미니맵(5 × 5칸) 설정으로 띄운다
#   ./mission1.sh go                 출발 신호를 보내고 끝난다. 이후 PC를 logout한다
#   ./mission1.sh stop               로봇을 멈춘다 (연습용. 대회 중에는 통신 금지)
# Pi 주소는 한 번 적으면 ~/.mission1_pi에 기억한다.
# 파이프라인은 ssh가 끊겨도 계속 돈다. go는 상태를 보지 않는다 (규정: 실행 명령 뒤 통신하면 실격).
set -e
cmd="${1:-}"
shift || true
mode=
for a in "$@"; do
    case "$a" in
        mini) mode=mini ;;
        *@*) echo "$a" > ~/.mission1_pi ;;
        *) echo "모르는 인자: $a"; exit 2 ;;
    esac
done
case "$cmd" in ready|go|stop) ;; *) sed -n 2,8p "$0"; exit 2 ;; esac
pi="$(cat ~/.mission1_pi 2>/dev/null || true)"
[ -n "$pi" ] || { echo "Pi 주소가 없습니다. 예: $0 $cmd pi@10.226.155.248"; exit 2; }

ssh -o ConnectTimeout=10 "$pi" CMD="$cmd" MODE="$mode" bash -s <<'REMOTE'
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/nav_ws/install/setup.bash
scripts=~/nav_ws/src/cube_perception/scripts

stop_all() {
    pkill -INT -f "[r]os2 launch cube_perception"
    sleep 4
    for p in "[n]av_ws/install" "[t]wist_mux" "[y]dlidar_ros2_driver" "[r]ealsense2_camera_node" "[t]urtlebot3_ros"; do
        pkill -f "$p"
    done
    sleep 2
    if pgrep -f "[n]av_ws/install|[t]wist_mux|[y]dlidar_ros2_driver|[r]ealsense2_camera_node|[t]urtlebot3_ros" > /dev/null; then
        echo "실패: 이전 프로세스가 남아 있습니다"
        exit 1
    fi
    ros2 daemon stop > /dev/null 2>&1
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*    # 남아 있으면 노드끼리 찾지 못해 출발 신호가 멈춘다
}

case "$CMD" in
ready)
    stop_all
    mkdir -p ~/mission_logs
    log=~/mission_logs/mission1_$(date +%Y%m%d_%H%M%S).log
    extra=
    [ "$MODE" = mini ] && extra="grid_nav_override:=mini"
    setsid nohup "$scripts/pi_mission_test.sh" planner:=grid_nav $extra > "$log" 2>&1 < /dev/null &
    echo "파이프라인을 띄우는 중 (로그: $log)"
    for i in $(seq 1 60); do
        names="$(timeout 10 ros2 service list 2>/dev/null)"
        if echo "$names" | grep -q "^/drive_node/enable$" && echo "$names" | grep -q "^/approach_node/enable$"; then
            echo "준비 완료. 로봇을 출발 칸에 놓고, 시작 신호에 go를 실행하세요."
            exit 0
        fi
        sleep 2
    done
    echo "실패: 2분 안에 준비되지 않았습니다. 로그를 확인하세요: $log"
    tail -5 "$log"
    exit 1
    ;;
go)
    if timeout 70 "$scripts/mission_start.sh" --quiet; then
        echo "출발 신호를 보냈습니다. 이제 PC를 logout하고 경기장에서 20 cm 밖으로 나가세요."
    else
        echo "실패: 출발 신호를 보내지 못했습니다. ready부터 다시 하세요."
        exit 1
    fi
    ;;
stop)
    timeout 70 "$scripts/mission_stop.sh" > /dev/null || true
    stop_all
    echo "정지했습니다."
    ;;
esac
REMOTE
