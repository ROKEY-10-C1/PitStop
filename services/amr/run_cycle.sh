#!/usr/bin/env bash
# 통합 셀 사이클 (Isaac PC): Isaac + Nav2 AMCL + mission.py + 셀 시퀀서 → amr_task.py auto (bring → discharge).
# 한 사이클 = 차 한 대(2026-12-03: 주문 디스패처를 없애고 이전 구조로 되돌림).
# 로그는 $CN7_AMR_LOG(기본 <저장소>/isaac/output/cycle_logs/cycle_<시각>/, git 제외).
#   services/amr/run_cycle.sh [--no-build] [--t-max 600]
#   services/amr/run_cycle.sh --cars 2       # AGV 1대로 차 1→2 연속(차마다 B 물리 몸체 되돌림, 2번째부터 출발점 순간이동, 2026-12-05)
#   services/amr/run_cycle.sh --agvs 3 --cars 3   # 주문 공정 장면: 충전 칸 1~3에 AGV 1~3, 차 k는 AGV k가 순간이동해 나른다(차례로)
#   services/amr/run_cycle.sh --wait         # 노드만 띄우고 action은 직접 보냄(다른 터미널에서 amr_task.py auto --in-slot 1, Ctrl+C로 끝)
#   services/amr/run_cycle.sh --nodes-only   # Isaac 앱으로 셀을 이미 열어 Play함: 지도 쪽 노드·시퀀서만 띄워 한 사이클
# 도메인: CN7_ROS_DOMAIN(기본 103). 셀·시퀀서·판별·비전·collector·모니터 모두 103으로 통일(2026-12-03).
# Isaac은 내장 Jazzy(isaac/run.sh), 나머지는 시스템 ROS 2 Jazzy — 프로세스마다 환경을 따로 연다.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD=--build; TMAX=600; ISAAC=1; WAIT=; CARS=1; AGVS=1
while [ $# -gt 0 ]; do case "$1" in --no-build) BUILD=;; --t-max) TMAX="$2"; shift;; --nodes-only) ISAAC=;; --wait) WAIT=1;; --cars) CARS="$2"; shift;; --agvs) AGVS="$2"; shift;; esac; shift; done
export CN7_ROS_DOMAIN="${CN7_ROS_DOMAIN:-103}"
LOG="${CN7_AMR_LOG:-$REPO/isaac/output/cycle_logs/cycle_$(date +%m%d_%H%M%S)}"; mkdir -p "$LOG"; echo "로그: $LOG"
pids=()
set -m   # 백그라운드 작업마다 별도 프로세스 그룹: Ctrl+C가 자식에게 직접 가지 않으니 cleanup이 그룹 단위로 정리한다
CLEANED=
cleanup() {  # 그룹 전체(ros2 launch·python 자식 포함)에 INT → 대기 → TERM → KILL 순으로 끝낸다. 한 번만 실행
    [ -n "$CLEANED" ] && return; CLEANED=1; trap '' INT TERM
    local p sig i alive
    echo; echo "종료 정리 중..."
    for sig in INT TERM KILL; do
        for p in "${pids[@]}"; do kill -"$sig" -- "-$p" 2>/dev/null || true; done
        for i in $(seq 1 10); do   # 최대 5 s 대기
            alive=
            for p in "${pids[@]}"; do kill -0 -- "-$p" 2>/dev/null && alive=1; done
            [ -z "$alive" ] && break; sleep 0.5
        done
        [ -z "$alive" ] && break
    done
    pkill -f "services/amr/scan_merge.py" 2>/dev/null || true
    wait 2>/dev/null || true
    echo "종료 완료"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [ -n "$ISAAC" ]; then
    "$REPO/isaac/run.sh" $BUILD --t-max "$TMAX" --cars "$CARS" --agvs "$AGVS" > "$LOG/isaac.log" 2>&1 & pids+=($!)
    echo "Isaac 시작 대기 (첫 [CellGraph] 로그)..."
    for _ in $(seq 1 180); do grep -q "\[CellGraph\]" "$LOG/isaac.log" 2>/dev/null && break; sleep 2; done
fi

ros() {  # 시스템 ROS 2 Jazzy 환경에서 명령 하나 (켜 둔 venv의 python3는 빼고)
    ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH VIRTUAL_ENV
      PATH="$(printf %s "$PATH" | tr : '\n' | grep -Ev '/(\.venv|venvs)/' | paste -sd:)"
      source /opt/ros/jazzy/setup.bash
      source "$REPO/services/amr/ws/install/setup.bash"
      export ROS_DOMAIN_ID="$CN7_ROS_DOMAIN"
      "$@" )
}
bg() {  # 로그 파일, 명령...: 백그라운드로 띄우고 종료 정리 목록(pids)에 넣는다
    local out="$1"; shift
    "$@" > "$out" 2>&1 & pids+=($!)
}
MSGS="$REPO/services/amr/ws/src/cn7_fleet_msgs"
if [ ! -f "$REPO/services/amr/ws/install/setup.bash" ] || [ -n "$(find "$MSGS" -newer "$REPO/services/amr/ws/install/setup.bash" -type f)" ]; then
    # action 메시지 cn7_fleet_msgs (처음 한 번, 메시지가 바뀌면 다시). venv의 python3를 피해 시스템 PATH로 빌드한다
    ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH VIRTUAL_ENV; export PATH=/usr/bin:/bin
      source /opt/ros/jazzy/setup.bash
      cd "$REPO/services/amr/ws" && colcon build --base-paths src > "$LOG/colcon.log" 2>&1 )
fi
# AMR 1의 노드는 네임스페이스 /amr_1, TF는 /amr_1/tf (common/amr_topics.py, 2026-12-02)
NS=amr_1; NSR=(-r "__ns:=/$NS" -r /tf:=tf -r /tf_static:=tf_static)
LOC_LAUNCH="$REPO/services/amr/launch/localization.launch.py"
LOC_TRIES=3; LOC_WAIT=60   # 시도 횟수, 시도마다 active를 기다리는 시간(s)

# localization(map_server·amcl)은 lifecycle manager가 순서대로 켠다. 응답이 한 번 유실되면 manager가 멈춰 amcl이 꺼진 채로 남고
# (map→odom TF 없음 → mission.py가 위치를 못 잡아 action 서버가 안 열림, 2026-12-03 order_7) → 둘이 active가 될 때까지 확인하고 아니면 다시 띄운다
# AGV마다(네임스페이스 $1) 따로 띄우고 따로 확인한다(--agvs 3: amr_1~3, 2026-12-05)
# AGV가 여러 대면 지도는 /cell/map_server 하나를 같이 쓰고(map_server.launch.py) AGV마다 AMCL만 띄운다
SHARED=false; [ "$AGVS" -gt 1 ] && SHARED=true
loc_nodes() { if [ "$SHARED" = true ]; then echo amcl; else echo map_server amcl; fi; }
loc_active() { local n; for n in $(loc_nodes); do ros ros2 lifecycle get "/$1/$n" 2>/dev/null | grep -q '^active' || return 1; done; }
loc_stop() {
    pkill -INT -f "$LOC_LAUNCH namespace:=$1" || true; sleep 5
    pkill -KILL -f "$LOC_LAUNCH namespace:=$1" || true; pkill -f "services/amr/scan_merge.py.*/$1" || true; sleep 2
}
start_localization() {  # $1 네임스페이스. active가 되면 0, LOC_TRIES회 모두 실패하면 1
    local i t ns=$1
    for i in $(seq 1 "$LOC_TRIES"); do
        bg "$LOG/nav2_${ns}_$i.log" ros ros2 launch "$LOC_LAUNCH" namespace:=$ns shared_map:=$SHARED
        ln -sf "nav2_${ns}_$i.log" "$LOG/nav2_$ns.log"
        echo "localization $ns 활성 대기 ($i/$LOC_TRIES)..."
        # lifecycle manager가 "Aborting bringup"을 남기면 기다려도 active가 되지 않으니 바로 다시 띄운다. 대기 한도는
        # 횟수가 아니라 시간으로 잰다(ros2 lifecycle get 한 번이 수 초라 횟수로 세면 60 s가 수 분이 된다, 2026-12-03)
        local until=$((SECONDS + LOC_WAIT))
        while [ $SECONDS -lt $until ]; do
            loc_active "$ns" && return 0
            grep -q "Aborting bringup" "$LOG/nav2_${ns}_$i.log" 2>/dev/null && break
            sleep 2
        done
        echo "localization $ns가 active가 되지 않음 → 다시 띄움" >&2
        loc_stop "$ns"
    done
    return 1
}
start_map_server() {  # 공유 지도: AGV별 localization과 같은 재시도(lifecycle 응답 유실, 2026-12-05 spike16에서 AMCL 3개가 지도 없이 멈춤)
    local i
    for i in $(seq 1 "$LOC_TRIES"); do
        bg "$LOG/map_server_$i.log" ros ros2 launch "$REPO/services/amr/launch/map_server.launch.py"
        ln -sf "map_server_$i.log" "$LOG/map_server.log"
        echo "지도 서버 활성 대기 ($i/$LOC_TRIES)..."
        local until=$((SECONDS + LOC_WAIT))
        while [ $SECONDS -lt $until ]; do
            ros ros2 lifecycle get /cell/map_server 2>/dev/null | grep -q '^active' && return 0
            grep -qE "Aborting bringup|failed to send response" "$LOG/map_server_$i.log" 2>/dev/null && break
            sleep 2
        done
        echo "지도 서버가 active가 되지 않음 → 다시 띄움" >&2
        pkill -INT -f "[m]ap_server.launch.py" || true; sleep 5
        pkill -KILL -f "[m]ap_server.launch.py" || true; pkill -KILL -f "[n]av2_map_server.*__ns:=/cell" || true; sleep 2
    done
    return 1
}
if [ "$SHARED" = true ]; then
    start_map_server || { echo "지도 서버 $LOC_TRIES회 시도 모두 실패 — $LOG/map_server_*.log 확인" >&2; exit 1; }
fi
for k in $(seq 1 "$AGVS"); do
    start_localization "amr_$k" || { echo "localization amr_$k $LOC_TRIES회 시도 모두 실패 — $LOG/nav2_*.log 확인" >&2; exit 1; }
done
bg "$LOG/mission.log" ros python3 "$REPO/services/amr/mission.py" --ros-args "${NSR[@]}" -p use_sim_time:=true -p reset_state:=true
for k in $(seq 2 "$AGVS"); do
    bg "$LOG/mission_amr_$k.log" ros python3 "$REPO/services/amr/mission.py" --ros-args -r "__ns:=/amr_$k" -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true -p reset_state:=true
done
bg "$LOG/sequencer.log" ros "$REPO/isaac/tools/cell_sequencer.sh" --cars "$CARS"
bg "$LOG/amr_state.log" ros ros2 topic echo /$NS/state std_msgs/msg/String
bg "$LOG/lane_trace.log" ros python3 "$REPO/services/amr/lane_trace.py" record --out "$LOG/lane_trace.jsonl" --ros-args "${NSR[@]}" -p use_sim_time:=true   # 레인 이탈 실측(정답 vs AMCL)
echo "action 서버 대기..."
for _ in $(seq 1 120); do grep -q "action 서버 준비" "$LOG/mission.log" 2>/dev/null && break; sleep 2; done
if [ -n "$WAIT" ]; then
    echo "action 대기 중. 보내기: services/amr/amr_task.py auto --in-slot 1   (작업이 끝나면 자동 종료, 중간에 끝: Ctrl+C)"
    # 끝 판정: /state에서 마지막 picked 뒤에 charging이 나오면 정상 종료, dock_failed면 실패 종료(이전 실행의 latched 값은 무시)
    while :; do
        r=$(grep -o "data: .*" "$LOG/amr_state.log" 2>/dev/null | awk '/picked/{p=NR} /charging/{c=NR} /dock_failed/{f=NR} END{ if (p && c>p) print "done"; else if (p && f>p) print "failed" }' || true)   # state 로그가 비어 grep이 1을 내도 set -e·pipefail로 스크립트가 죽지 않게 한다(2026-12-03)
        [ -n "$r" ] && break; sleep 3
    done
    echo "작업 $r — 정리하고 끝냅니다"
else
if [ "$AGVS" -gt 1 ]; then              # 주문 공정 장면: 차 k = AGV k(충전 칸 k에서 출발점으로 순간이동)
    # 겹쳐 달린다(2026-12-05): 앞 차가 B에 도킹하면(bring done) 다음 AGV가 출발해 게이트에서 /cell/gate_clear를 기다린다
    tpids=()
    for k in $(seq 1 "$CARS"); do
        if [ "$k" -gt 1 ]; then
            prev=$((k-1))
            until grep -q "결과 bring: done" "$LOG/task_$prev.log" 2>/dev/null; do
                kill -0 "${tpids[-1]}" 2>/dev/null || { echo "차 $prev 작업이 bring 전에 끝남 — 차 $k 시작 안 함"; break 2; }
                sleep 2
            done
            echo "차 $prev B 도킹 → AGV $k 출발"
        fi
        ros python3 "$REPO/services/amr/amr_task.py" --ns "/amr_$k" auto --in-slot "$k" --teleport > "$LOG/task_$k.log" 2>&1 &
        tpids+=($!)
    done
    for p in "${tpids[@]}"; do wait "$p" || true; done
    cat "$LOG"/task_*.log > "$LOG/task.log"
else
    ros python3 "$REPO/services/amr/amr_task.py" auto --in-slot 1 2>&1 | tee "$LOG/task.log"
    for k in $(seq 2 "$CARS"); do      # 차 k: 충전 칸에 선 AGV를 출발점으로 옮겨 입고 칸 k에서 시작
        ros python3 "$REPO/services/amr/amr_task.py" auto --in-slot "$k" --teleport 2>&1 | tee -a "$LOG/task.log"
    done
fi
fi
if [ -n "$ISAAC" ]; then
    echo "Isaac 끝 대기 (charging → RESULT)..."
    for _ in $(seq 1 120); do grep -q "^RESULT" "$LOG/isaac.log" && break; sleep 2; done
    grep "^RESULT" "$LOG/isaac.log" || echo "RESULT 없음"
fi
grep -o "data: .*" "$LOG/amr_state.log" | tr '\n' ' '; echo
python3 "$REPO/services/amr/lane_trace.py" report "$LOG/lane_trace.jsonl" | tee "$LOG/lane_trace.txt" || true
