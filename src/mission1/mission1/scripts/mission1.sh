#!/usr/bin/env bash
# 임무 1 실행. 노트북에서 실행하면 ssh로 Pi에 명령을 보낸다.
#   ./mission1.sh ready pi@<Pi IP>   파이프라인을 띄우고 출발 신호를 기다린다. 로봇은 움직이지 않는다
#   ./mission1.sh ready mini         미니맵(5 × 5칸) 설정으로 띄운다
#   ./mission1.sh go                 출발 신호를 보내고 끝난다. 이후 PC를 logout한다
#   ./mission1.sh stop               로봇을 멈춘다 (연습용. 대회 중에는 통신 금지)
# Pi 주소는 한 번 적으면 ~/.mission1_pi에 기억한다.
# 파이프라인은 시스템 서비스로 띄워 ssh를 모두 닫아도 계속 돈다. Pi에 비밀번호 없는 sudo가 있어야 한다.
# go는 상태를 보지 않는다 (규정: 실행 명령 뒤 통신하면 실격).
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

# ready에서 연 ssh 연결을 go가 다시 쓴다. 새로 접속하면 1초가 넘게 걸린다.
# stop은 끊긴 연결에 묶이지 않게 새로 접속하고, Wi-Fi가 잠깐 끊겨도 닿도록 여러 번 시도한다
control=~/.ssh/mission1-%C
case "$cmd" in
    ready) opts=(-o ControlMaster=auto -o "ControlPath=$control" -o ControlPersist=30m -o ServerAliveInterval=5 -o ServerAliveCountMax=3) ;;
    go) opts=(-o ControlMaster=no -o "ControlPath=$control") ;;
    stop) opts=(-o ControlPath=none -o ConnectionAttempts=6) ;;
esac
close_control() { ssh -o "ControlPath=$control" -O exit "$pi" > /dev/null 2>&1 || true; }

if ! ssh -o ConnectTimeout=8 "${opts[@]}" "$pi" CMD="$cmd" MODE="$mode" bash -s <<'REMOTE'
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
source /opt/ros/jazzy/setup.bash
scripts=~/nav_ws/src/cube_perception/scripts
if [ "$CMD" != go ]; then       # go는 std_srvs만 쓴다. 출발을 늦추지 않는다
    source ~/ros2_ws/install/setup.bash
    source ~/nav_ws/install/setup.bash
fi

unit=mission1-pipeline

stop_all() {
    sudo -n systemctl stop "$unit" 2>/dev/null || true
    sudo -n systemctl reset-failed "$unit" 2>/dev/null || true
    pkill -INT -f "[r]os2 launch cube_perception"
    pkill -INT -f "[r]os2 bag record"             # 녹화 파일을 닫는다. 파이프라인이 내려가도 남아 있었다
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
    # Wi-Fi 절전이 켜져 있으면 노트북에서 Pi가 잠깐씩 안 보일 수 있다. 재부팅하면 다시 켜지므로 매번 끈다
    sudo -n iw dev wlan0 set power_save off 2>/dev/null || true
    # 로그인 세션이 모두 닫히면 그 안의 프로세스도 내려가므로(2026-11-01 실기) 세션 밖의 서비스로 띄운다
    if ! sudo -n systemd-run --quiet --collect --unit="$unit" --uid="$(id -un)" --gid="$(id -gn)" \
            --setenv=ROS_DOMAIN_ID="$ROS_DOMAIN_ID" -p KillSignal=SIGINT -p TimeoutStopSec=10 \
            /bin/bash -c "exec $scripts/pi_mission_test.sh planner:=grid_nav $extra > $log 2>&1 < /dev/null"; then
        echo "실패: 파이프라인 서비스를 띄우지 못했습니다. Pi에 비밀번호 없는 sudo가 필요합니다."
        exit 1
    fi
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
    rc=0
    timeout 20 python3 "$scripts/mission_go.py" on || rc=$?
    if [ "$rc" = 2 ]; then
        echo "실패: 파이프라인이 떠 있지 않습니다. ready부터 다시 하세요."
        exit 1
    fi
    if [ "$rc" = 0 ]; then
        echo "출발 신호를 보냈습니다. 이제 PC를 logout하고 경기장에서 20 cm 밖으로 나가세요."
    else
        echo "실패: 출발 신호를 보내지 못했습니다. ready부터 다시 하세요."
        exit 1
    fi
    ;;
stop)
    # 노드가 없으면 서비스 호출이 끝나지 않으므로 오래 기다리지 않는다. 어차피 아래에서 프로세스를 내린다
    timeout 15 python3 "$scripts/mission_go.py" off > /dev/null 2>&1 || true
    stop_all
    echo "정지했습니다."
    ;;
esac
REMOTE
then
    if [ "$cmd" = stop ]; then
        echo "실패: Pi에 닿지 못했거나 정지 중 오류가 났습니다. 로봇이 움직이고 있으면 전원으로 멈추세요."
    fi
    exit 1
fi
# 규정: 실행 명령 뒤에는 통신하지 않는다. go와 stop이 끝나면 ready에서 연 연결도 닫는다
[ "$cmd" = ready ] || close_control
