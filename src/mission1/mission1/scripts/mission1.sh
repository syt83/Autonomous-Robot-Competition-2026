#!/usr/bin/env bash
# 임무 1 실행. 노트북에서 실행하면 ssh로 Pi에 명령을 보낸다.
#   ./mission1.sh ready pi@<Pi IP>   파이프라인을 띄우고 출발 신호를 기다린다. 로봇은 움직이지 않는다
#   ./mission1.sh ready mini         미니맵(5 × 5칸) 설정으로 띄운다
#   ./mission1.sh check              출발 전 점검. go와 같은 길로 접속해 파이프라인과 출발 서비스가 살아 있는지만 본다.
#                                    로봇은 움직이지 않는다. ready 뒤 오래 기다렸거나 노트북을 덮었다 열었으면 go 전에 한다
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
case "$cmd" in ready|check|go|stop) ;; *) sed -n 2,10p "$0"; exit 2 ;; esac
pi="$(cat ~/.mission1_pi 2>/dev/null || true)"
[ -n "$pi" ] || { echo "Pi 주소가 없습니다. 예: $0 $cmd pi@10.226.155.248"; exit 2; }

# ready에서 연 ssh 연결을 go가 다시 쓴다. 새로 접속하면 1초가 넘게 걸린다.
# stop은 끊긴 연결에 묶이지 않게 새로 접속하고, Wi-Fi가 잠깐 끊겨도 닿도록 여러 번 시도한다
control=~/.ssh/mission1-%C
direct=(-o ControlPath=none -o ConnectionAttempts=6)
master=(-o ControlMaster=auto -o "ControlPath=$control" -o ControlPersist=30m -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
case "$cmd" in
    ready) opts=("${master[@]}") ;;
    go|check)
        # ready 연결은 Wi-Fi가 15초 넘게 멎으면 스스로 닫힌다. 닫힌 연결을 쓰면 "read from master failed"만 찍고
        # 출발 신호 없이 끝났다 (2026-11-04 실기, ready 1~2분 뒤). 살아 있을 때만 쓰고 아니면 새로 접속한다
        if ssh -o "ControlPath=$control" -O check "$pi" > /dev/null 2>&1; then
            opts=(-o ControlMaster=no -o "ControlPath=$control")
        elif [ "$cmd" = check ]; then
            # 점검 때 새로 연 연결을 남겨 두어 go가 빠르게 쓰게 한다 (노트북을 덮었다 열면 ready 연결이 죽어 있다)
            echo "ready 연결이 끊겨 있어 새로 접속합니다"
            opts=("${master[@]}" -o ConnectionAttempts=6)
        else
            echo "ready 연결이 끊겨 있어 새로 접속합니다"
            opts=("${direct[@]}")
        fi
        ;;
    stop) opts=("${direct[@]}") ;;
esac
close_control() { ssh -o "ControlPath=$control" -O exit "$pi" > /dev/null 2>&1 || true; }

started=$(mktemp)
trap 'rm -f "$started"' EXIT
# Pi에서 원격 스크립트가 시작됐는지 started 파일로 안다 (실패 안내를 가르는 데 쓴다).
# 주행·접근 노드는 두 번째 출발 신호를 무시하므로(2026-11-12) go는 끊기면 새로 접속해 다시 보낸다
run_remote() {
    : > "$started"
    ssh -o ConnectTimeout=8 "$@" "$pi" CMD="$cmd" MODE="$mode" bash -s <<< "$remote" | {
        IFS= read -r first && { [ "$first" = "@started" ] && echo 1 > "$started" || echo "$first"; }
        cat
    }
    return "${PIPESTATUS[0]}"
}

remote=$(cat <<'REMOTE'
echo "@started"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # ROS 통신은 Pi 안에서만. 기본(SUBNET)이면 Wi-Fi가 다시 붙을 때 센서 데이터가 6~9초 끊겼다 (2026-11-12 시험)
source /opt/ros/jazzy/setup.bash
scripts=~/nav_ws/src/cube_perception/scripts
if [ "$CMD" != go ] && [ "$CMD" != check ]; then       # go는 std_srvs만 쓴다. 출발을 늦추지 않는다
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
    # pi 사용자의 로그인 세션이 모두 끝나면 systemd-logind(RemoveIPC)가 pi의 공유 메모리를 지워 노드끼리 데이터가 끊긴다
    # (2026-11-04 대회 임무 2: go 뒤 ssh가 끊기고 13초 만에 카메라·라이다·녹화가 끊겼다). linger가 켜져 있으면 지우지 않는다
    if [ "$(loginctl show-user "$(id -un)" -p Linger --value 2>/dev/null)" != yes ]; then
        echo "실패: Pi에 linger가 꺼져 있습니다. 이대로면 go 뒤 노트북 연결이 끊길 때 센서 데이터가 끊깁니다."
        echo "      Pi에서 한 번만 실행하세요: sudo loginctl enable-linger $(id -un)"
        exit 1
    fi
    # 준비부터 경기 끝까지 시계가 바뀌지 않게 시계 동기화(NTP)를 끈다. stop에서 다시 켠다.
    # 2026-11-12 시험: 대기 중 시계가 10분 뒤로 가자 노드 타이머가 시계가 따라올 때까지 3분 멈췄다 (임무 2는 2026-11-03 대기 22분쯤 노드가 죽었다)
    if ! sudo -n timedatectl set-ntp false 2>/dev/null; then
        echo "경고: 시계 동기화를 끄지 못했습니다. 대기 중 시계가 바뀌면 노드 타이머가 멈출 수 있습니다."
    fi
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
check)
    # 출발 전 점검. 서비스만 찾고 부르지 않는다
    if ! systemctl is-active --quiet "$unit"; then
        echo "실패: 파이프라인이 내려가 있습니다. ready부터 다시 하세요."
        exit 1
    fi
    if timeout 20 python3 "$scripts/mission_go.py" check > /dev/null; then
        echo "점검 통과: 파이프라인이 돌고 있고 출발 서비스가 보입니다. 시작 신호에 go를 실행하세요."
    else
        echo "실패: 출발 서비스가 보이지 않습니다. ready부터 다시 하세요."
        exit 1
    fi
    ;;
stop)
    # 노드가 없으면 서비스 호출이 끝나지 않으므로 오래 기다리지 않는다. 어차피 아래에서 프로세스를 내린다
    timeout 15 python3 "$scripts/mission_go.py" off > /dev/null 2>&1 || true
    sudo -n timedatectl set-ntp true 2>/dev/null || true     # ready에서 끈 시계 동기화를 다시 켠다
    stop_all
    echo "정지했습니다."
    ;;
esac
REMOTE
)

rc=0
run_remote "${opts[@]}" || rc=$?
if [ "$rc" = 255 ] && { [ "$cmd" = go ] || [ "$cmd" = check ]; }; then
    # 연결 문제(ssh 255). ready 연결이 확인 직후 끊겼거나 보내는 중 끊긴 경우. 새로 접속해 한 번 더 보낸다.
    # 이미 출발했으면 노드가 두 번째 신호를 무시한다
    echo "Pi와 연결이 끊겨 새로 접속해 다시 보냅니다"
    rc=0
    run_remote "${direct[@]}" || rc=$?
fi
if [ "$rc" != 0 ]; then
    if [ "$cmd" = stop ]; then
        echo "실패: Pi에 닿지 못했거나 정지 중 오류가 났습니다. 로봇이 움직이고 있으면 전원으로 멈추세요."
    elif [ "$rc" = 255 ] && [ "$cmd" = go ]; then
        echo "실패: Pi에 닿지 못했습니다. Wi-Fi를 확인하고 go를 다시 실행하세요 (이미 출발했으면 두 번째 신호는 무시됩니다)."
    elif [ "$rc" = 255 ] && [ "$cmd" = check ]; then
        echo "실패: Pi에 닿지 못했습니다. Wi-Fi를 확인하고 다시 점검하세요."
    fi
    exit 1
fi
# 규정: 실행 명령 뒤에는 통신하지 않는다. go와 stop이 끝나면 ready에서 연 연결도 닫는다
[ "$cmd" = ready ] || [ "$cmd" = check ] || close_control
