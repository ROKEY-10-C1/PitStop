#!/usr/bin/env bash
# 통합 셀 사이클 (Isaac PC): Isaac + Nav2 AMCL + mission.py + 셀 시퀀서 + 주문 디스패처(/cell/order 액션).
# 주문(액션)이 들어오면 공정이 진행된다(2026-12-02). 기본은 주문 CN7-001 한 건을 보내고 결과를 기다린다.
# 로그는 $CN7_AMR_LOG(기본 ~/cn7_amr_logs/cycle_<시각>/).
#   services/amr/run_cycle.sh [--no-build] [--t-max 600] [--orders "CN7-001 CN7-002"]
#   services/amr/run_cycle.sh --wait         # 띄우기만 하고 주문을 기다림(다른 터미널·관제에서 services/amr/cell_order.py로 보냄, Ctrl+C로 끝)
#   services/amr/run_cycle.sh --nodes-only   # Isaac 앱으로 셀을 이미 열어 Play함: 지도 쪽 노드·시퀀서·디스패처만 띄움
# 도메인: CN7_ROS_DOMAIN(기본 103). 셀·시퀀서·판별·비전·collector·모니터 모두 103으로 통일(2026-12-03).
# Isaac은 내장 Jazzy(isaac/run.sh), 나머지는 시스템 ROS 2 Jazzy — 프로세스마다 환경을 따로 연다.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
BUILD=--build; TMAX=600; ISAAC=1; ORDERS="CN7-001"; WAIT=
while [ $# -gt 0 ]; do case "$1" in --no-build) BUILD=;; --t-max) TMAX="$2"; shift;; --nodes-only) ISAAC=;;
    --orders) ORDERS="$2"; shift;; --wait) WAIT=1;; esac; shift; done
export CN7_ROS_DOMAIN="${CN7_ROS_DOMAIN:-103}"
LOG="${CN7_AMR_LOG:-$HOME/cn7_amr_logs/cycle_$(date +%m%d_%H%M%S)}"; mkdir -p "$LOG"; echo "로그: $LOG"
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
    "$REPO/isaac/run.sh" $BUILD --t-max "$TMAX" > "$LOG/isaac.log" 2>&1 & pids+=($!)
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
# AMR k의 노드는 네임스페이스 /amr_k, TF는 /amr_k/tf (common/amr_topics.py, 2026-12-02).
# 동시 주문(2026-12-03): AMR 1~3을 모두 띄운다. 주문 시작 순서대로 AMR 1, 2, 3이 쓰인다(order_book.py)
AMRS="1 2 3"
LOC_LAUNCH="$REPO/services/amr/launch/localization.launch.py"
LOC_TRIES=3; LOC_WAIT=60   # 시도 횟수, 시도마다 active를 기다리는 시간(s)

# localization(map_server·amcl)은 lifecycle manager가 순서대로 켠다. 응답이 한 번 유실되면 manager가 멈춰 amcl이 꺼진 채로 남고
# (map→odom TF 없음 → mission.py가 위치를 못 잡아 action 서버가 안 열림, 2026-12-03 order_7) → 둘이 active가 될 때까지 확인하고 아니면 다시 띄운다
loc_active() { local n; for n in map_server amcl; do ros ros2 lifecycle get "/$NS/$n" 2>/dev/null | grep -q '^active' || return 1; done; }
loc_stop() {   # 이 AMR($NS)의 localization만 끈다(다른 AMR은 그대로)
    pkill -INT -f "$LOC_LAUNCH namespace:=$NS" || true; sleep 5
    pkill -KILL -f "$LOC_LAUNCH namespace:=$NS" || true; pkill -f "services/amr/scan_merge.py.*/$NS" || true; sleep 2
}
start_localization() {  # active가 되면 0, LOC_TRIES회 모두 실패하면 1
    local i t
    for i in $(seq 1 "$LOC_TRIES"); do
        bg "$LOG/nav2_${NS}_$i.log" ros ros2 launch "$LOC_LAUNCH" namespace:=$NS
        echo "$NS localization 활성 대기 ($i/$LOC_TRIES)..."
        for t in $(seq 1 $((LOC_WAIT / 2))); do loc_active && return 0; sleep 2; done
        echo "$NS localization이 active가 되지 않음 → 다시 띄움" >&2
        loc_stop
    done
    return 1
}
for k in $AMRS; do
    NS=amr_$k; NSR=(-r "__ns:=/$NS" -r /tf:=tf -r /tf_static:=tf_static)
    if ! start_localization; then
        [ "$k" = 1 ] && { echo "$NS localization $LOC_TRIES회 시도 모두 실패 — $LOG/nav2_${NS}_*.log 확인" >&2; exit 1; }
        echo "$NS localization 실패 — 이 AMR의 주문은 미션 없음으로 끝난다($LOG/nav2_${NS}_*.log)" >&2
        continue
    fi
    bg "$LOG/mission_$k.log" ros python3 "$REPO/services/amr/mission.py" --ros-args "${NSR[@]}" -p use_sim_time:=true -p reset_state:=true
    bg "$LOG/amr_state_$k.log" ros ros2 topic echo /$NS/state std_msgs/msg/String
    bg "$LOG/lane_trace_$k.log" ros python3 "$REPO/services/amr/lane_trace.py" record --out "$LOG/lane_trace_$k.jsonl" --ros-args "${NSR[@]}" -p use_sim_time:=true   # 레인 이탈 실측(정답 vs AMCL)
done
# 예전 이름(AMR 1)으로도 볼 수 있게
ln -sf mission_1.log "$LOG/mission.log"; ln -sf amr_state_1.log "$LOG/amr_state.log"; ln -sf nav2_amr_1_1.log "$LOG/nav2.log"
bg "$LOG/sequencer.log" ros "$REPO/isaac/tools/cell_sequencer.sh"
bg "$LOG/dispatcher.log" ros python3 "$REPO/services/amr/cell_dispatcher.py" --ros-args -p use_sim_time:=true
echo "action 서버 대기..."
for _ in $(seq 1 120); do grep -q "action 서버 준비" "$LOG/mission_1.log" 2>/dev/null && break; sleep 2; done
if [ -n "$WAIT" ]; then
    echo "주문 대기 중 (/cell/order). 보내기: services/amr/cell_order.py CN7-001   끝: Ctrl+C"
    bg "$LOG/order_state.log" ros ros2 topic echo /cell/order_state std_msgs/msg/String
    while :; do sleep 5; done
fi
# shellcheck disable=SC2086
ros python3 "$REPO/services/amr/cell_order.py" $ORDERS 2>&1 | tee "$LOG/task.log"
if [ -n "$ISAAC" ]; then
    echo "Isaac 끝 대기 (charging → RESULT)..."
    for _ in $(seq 1 120); do grep -q "^RESULT" "$LOG/isaac.log" && break; sleep 2; done
    grep "^RESULT" "$LOG/isaac.log" || echo "RESULT 없음"
fi
grep -o "data: .*" "$LOG/amr_state.log" | tr '\n' ' '; echo
python3 "$REPO/services/amr/lane_trace.py" report "$LOG/lane_trace_1.jsonl" | tee "$LOG/lane_trace.txt" || true
