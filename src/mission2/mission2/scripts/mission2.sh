#!/usr/bin/env bash
# 임무 2 실행. 노트북에서 실행하면 ssh로 Pi에 명령을 보낸다. 자세한 설명은 같은 폴더의 README.md
#   ./mission2.sh ready pi@<Pi IP>   전체를 띄우고 출발 준비(센서, 그리퍼 열림)가 될 때까지 기다린다. 로봇은 움직이지 않는다
#   ./mission2.sh check              출발 전 점검. 파이프라인과 출발 대기 노드가 살아 있는지만 본다. 로봇은 움직이지 않는다.
#                                    ready 뒤 오래 기다렸거나 노트북을 덮었다 열었으면 go 전에 한다
#   ./mission2.sh go                 출발 신호. Pi의 출발 대기 노드에 한 줄을 쓰고 끝난다. 이후 PC를 logout한다
#   ./mission2.sh stop               로봇을 멈추고 전체를 내린다 (연습용. 대회 중에는 통신 금지)
#   ./mission2.sh fetch              Pi의 경기 기록(~/bags/mission2)을 노트북 ~/bags/mission2로 가져온다
# 그 밖의 인자는 ready의 launch 인자로 넘긴다. 예: ./mission2.sh ready gripper_hardware:=false
# Pi 주소는 한 번 적으면 ~/.mission2_pi에 기억한다.
# 전체는 시스템 서비스로 띄워 ssh를 모두 닫아도 계속 돈다. Pi에 비밀번호 없는 sudo가 있어야 한다.
# go는 상태를 보지 않는다 (규정: 실행 명령 뒤 통신하면 실격).
set -e
cmd="${1:-}"
shift || true
launch_args=()
for a in "$@"; do
    case "$a" in
        *@*) echo "$a" > ~/.mission2_pi ;;
        *:=*) launch_args+=("$a") ;;
        *) echo "모르는 인자: $a"; exit 2 ;;
    esac
done
case "$cmd" in ready|check|go|stop|fetch) ;; *) sed -n 2,12p "$0"; exit 2 ;; esac
pi="$(cat ~/.mission2_pi 2>/dev/null || true)"
[ -n "$pi" ] || { echo "Pi 주소가 없습니다. 예: $0 $cmd pi@10.226.155.248"; exit 2; }

if [ "$cmd" = fetch ]; then
    mkdir -p ~/bags/mission2
    rsync -a "$pi":bags/mission2/ ~/bags/mission2/
    echo "가져옴: ~/bags/mission2 ($(ls ~/bags/mission2 | tail -1))"
    exit 0
fi

# ready에서 연 ssh 연결을 go가 다시 쓴다. 새로 접속하면 1초가 넘게 걸린다.
# stop은 끊긴 연결에 묶이지 않게 새로 접속하고, Wi-Fi가 잠깐 끊겨도 닿도록 여러 번 시도한다
control=~/.ssh/mission2-%C
direct=(-o ControlPath=none -o ConnectionAttempts=6)
master=(-o ControlMaster=auto -o "ControlPath=$control" -o ControlPersist=30m -o ServerAliveInterval=5 -o ServerAliveCountMax=3)
case "$cmd" in
    ready) opts=("${master[@]}") ;;
    go|check)
        # ready 연결은 Wi-Fi가 15초 넘게 멎거나 노트북을 덮어 절전되면 닫힌다. 닫힌 연결을 쓰면 "read from master failed"만
        # 찍고 실패했다 (임무 1 2026-11-04 실기). 살아 있을 때만 쓰고 아니면 새로 접속한다
        if ssh -o "ControlPath=$control" -O check "$pi" > /dev/null 2>&1; then
            opts=(-o ControlMaster=no -o "ControlPath=$control")
        else
            echo "ready 연결이 끊겨 있어 새로 접속합니다"
            if [ "$cmd" = check ]; then opts=("${master[@]}" -o ConnectionAttempts=6); else opts=("${direct[@]}"); fi
        fi
        ;;
    stop) opts=("${direct[@]}") ;;
esac
close_control() { ssh -o "ControlPath=$control" -O exit "$pi" > /dev/null 2>&1 || true; }

if [ "$cmd" = go ]; then
    # 가장 빠른 길: ROS를 불러오지 않고 출발 대기 노드(mission2_starter)의 FIFO에 한 줄만 쓴다.
    # 읽는 쪽이 없으면 쓰기가 막히므로 3초에서 끊는다
    # 두 번째 go는 mission2_node가 무시한다(already enabled). 연결 문제(ssh 255)면 새로 접속해 한 번 더 보낸다
    t0=$(date +%s%N)
    send='[ -p ~/.mission2/go ] && [ -f ~/.mission2/ready ] && timeout 3 sh -c "echo go > ~/.mission2/go"'
    rc=0; retried=
    ssh -o ConnectTimeout=5 "${opts[@]}" "$pi" "$send" || rc=$?
    if [ "$rc" = 255 ]; then
        retried=1
        echo "Pi와 연결이 끊겨 새로 접속해 다시 보냅니다"
        rc=0
        ssh -o ConnectTimeout=8 "${direct[@]}" "$pi" "$send" || rc=$?
    fi
    if [ "$rc" = 0 ]; then
        echo "출발 신호를 보냈습니다 ($(( ($(date +%s%N) - t0) / 1000000 )) ms). 이제 PC를 logout하고 경기장에서 20 cm 밖으로 나가세요."
        close_control
        exit 0
    fi
    if [ -n "$retried" ] && [ "$rc" != 255 ]; then
        # 첫 신호가 끊기기 전에 닿아 이미 출발했으면 준비 파일이 없어 다시 보내기가 실패한다
        echo "확인 필요: 다시 보내기가 실패했습니다. 첫 신호로 이미 출발했을 수 있으니 로봇을 보고 판단하세요."
    elif [ "$rc" = 255 ]; then
        echo "실패: Pi에 닿지 못했습니다. Wi-Fi를 확인하고 go를 다시 실행하세요 (이미 출발했으면 두 번째 신호는 무시됩니다)."
    else
        echo "실패: 출발 대기 노드가 준비되어 있지 않습니다. check로 확인하고 필요하면 ready부터 다시 하세요."
    fi
    exit 1
fi

if [ "$cmd" = check ]; then
    # 출발 전 점검. 신호는 쓰지 않는다. 연결은 닫지 않아 go가 바로 쓴다
    if ssh -o ConnectTimeout=8 "${opts[@]}" "$pi" \
        'systemctl is-active --quiet mission2-pipeline && [ -p ~/.mission2/go ] && [ -f ~/.mission2/ready ]'; then
        echo "점검 통과: 파이프라인이 돌고 있고 출발 대기 중입니다. 시작 신호에 go를 실행하세요."
        exit 0
    fi
    echo "실패: 파이프라인이나 출발 대기 노드가 준비되어 있지 않습니다 (또는 Pi에 닿지 못함). ready부터 다시 하세요."
    exit 1
fi

if ! ssh -o ConnectTimeout=8 "${opts[@]}" "$pi" CMD="$cmd" ARGS="${launch_args[*]}" bash -s <<'REMOTE'
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-30}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # ROS 통신은 Pi 안에서만. 기본(SUBNET)이면 Wi-Fi가 다시 붙을 때 센서 데이터가 6~9초 끊겼다 (2026-11-12 시험)
source /opt/ros/jazzy/setup.bash
scripts=~/mission2_ws/src/mission2/scripts
unit=mission2-pipeline

stop_all() {
    sudo -n systemctl stop "$unit" 2>/dev/null || true
    sudo -n systemctl reset-failed "$unit" 2>/dev/null || true
    pkill -INT -f "[r]os2 launch mission2"
    pkill -INT -f "[r]os2 bag record"             # 녹화 파일을 닫는다 (SIGINT여야 metadata.yaml이 써진다)
    sleep 4
    for p in "[m]ission2_ws/install" "[t]wist_mux" "[y]dlidar_ros2_driver" "[r]ealsense2_camera_node" "[t]urtlebot3_ros"; do
        pkill -f "$p"
    done
    sleep 2
    rm -f ~/.mission2/ready
    if pgrep -f "[m]ission2_ws/install|[t]wist_mux|[y]dlidar_ros2_driver|[r]ealsense2_camera_node|[t]urtlebot3_ros" > /dev/null; then
        echo "실패: 이전 프로세스가 남아 있습니다"
        exit 1
    fi
    ros2 daemon stop > /dev/null 2>&1
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*    # 남아 있으면 노드끼리 찾지 못한다 (임무 1 실기)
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
    log=~/mission_logs/mission2_$(date +%Y%m%d_%H%M%S).log
    sudo -n iw dev wlan0 set power_save off 2>/dev/null || true   # Wi-Fi 절전이 켜져 있으면 Pi가 잠깐씩 안 보인다
    # 로그인 세션이 모두 닫히면 그 안의 프로세스도 내려가므로(임무 1 2026-11-01 실기) 세션 밖의 서비스로 띄운다
    if ! sudo -n systemd-run --quiet --collect --unit="$unit" --uid="$(id -un)" --gid="$(id -gn)" \
            --setenv=ROS_DOMAIN_ID="$ROS_DOMAIN_ID" -p KillSignal=SIGINT -p TimeoutStopSec=10 \
            /bin/bash -c "exec $scripts/pi_mission2.sh $ARGS > $log 2>&1 < /dev/null"; then
        echo "실패: 서비스를 띄우지 못했습니다. Pi에 비밀번호 없는 sudo가 필요합니다."
        exit 1
    fi
    echo "띄우는 중 (로그: $log)"
    for i in $(seq 1 120); do
        if [ -f ~/.mission2/ready ] && [ -p ~/.mission2/go ]; then
            echo "준비 완료 (센서, 그리퍼 열림 확인). 로봇을 출발 칸에 중앙을 보게 놓고, 시작 신호에 go를 실행하세요."
            exit 0
        fi
        if ! systemctl is-active --quiet "$unit"; then
            echo "실패: 서비스가 내려갔습니다. 로그:"
            tail -20 "$log"
            exit 1
        fi
        sleep 1
    done
    echo "실패: 2분 안에 준비되지 않았습니다. 로그를 확인하세요: $log"
    grep -E "준비|대기|WARN|ERROR" "$log" | tail -8
    exit 1
    ;;
stop)
    # 출발 대기 노드가 살아 있으면 먼저 바퀴를 멈춘다. 없으면 아래에서 프로세스를 내린다
    [ -p ~/.mission2/go ] && timeout 2 sh -c "echo stop > ~/.mission2/go" 2>/dev/null || true
    sudo -n timedatectl set-ntp true 2>/dev/null || true     # ready에서 끈 시계 동기화를 다시 켠다
    stop_all
    echo "정지했습니다. 기록은 ~/bags/mission2 (노트북에서 ./mission2.sh fetch)"
    ;;
esac
REMOTE
then
    if [ "$cmd" = stop ]; then
        echo "실패: Pi에 닿지 못했거나 정지 중 오류가 났습니다. 로봇이 움직이고 있으면 전원으로 멈추세요."
    fi
    exit 1
fi
[ "$cmd" = ready ] || close_control
