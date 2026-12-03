#!/usr/bin/env bash
# 통합 셀 사이클 (Isaac PC): Isaac + Nav2 AMCL + mission.py + 셀 시퀀서 + 주문 디스패처(/cell/order 액션).
# 주문(액션)이 들어오면 공정이 진행된다(2026-12-02). 기본은 주문 CN7-001 한 건을 보내고 결과를 기다린다.
# 로그는 $CN7_AMR_LOG(기본 ~/cn7_amr_logs/cycle_<시각>/).
#   amr_nav/run_cycle.sh [--no-build] [--t-max 600] [--orders "CN7-001 CN7-002"]
#   amr_nav/run_cycle.sh --wait         # 띄우기만 하고 주문을 기다림(다른 터미널·관제에서 amr_nav/cell_order.py로 보냄, Ctrl+C로 끝)
#   amr_nav/run_cycle.sh --nodes-only   # Isaac 앱으로 셀을 이미 열어 Play함: 지도 쪽 노드·시퀀서·디스패처만 띄움
# 도메인: CN7_ROS_DOMAIN(기본 102). 셀·시퀀서·판별·비전·collector·모니터 모두 102로 통일(2026-12-02).
# Isaac은 내장 Jazzy(omnigraph/run.sh), 나머지는 시스템 ROS 2 Jazzy — 프로세스마다 환경을 따로 연다.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD=--build; TMAX=600; ISAAC=1; ORDERS="CN7-001"; WAIT=
while [ $# -gt 0 ]; do case "$1" in --no-build) BUILD=;; --t-max) TMAX="$2"; shift;; --nodes-only) ISAAC=;;
    --orders) ORDERS="$2"; shift;; --wait) WAIT=1;; esac; shift; done
export CN7_ROS_DOMAIN="${CN7_ROS_DOMAIN:-102}"
LOG="${CN7_AMR_LOG:-$HOME/cn7_amr_logs/cycle_$(date +%m%d_%H%M%S)}"; mkdir -p "$LOG"; echo "로그: $LOG"
pids=()
cleanup() { for p in "${pids[@]}"; do kill "$p" 2>/dev/null || true; done; }
trap cleanup EXIT

if [ -n "$ISAAC" ]; then
    "$REPO/omnigraph/run.sh" $BUILD --t-max "$TMAX" > "$LOG/isaac.log" 2>&1 & pids+=($!)
    echo "Isaac 시작 대기 (첫 [CellGraph] 로그)..."
    for _ in $(seq 1 180); do grep -q "\[CellGraph\]" "$LOG/isaac.log" 2>/dev/null && break; sleep 2; done
fi

ros() {  # 시스템 ROS 2 Jazzy 환경에서 명령 하나 (켜 둔 venv의 python3는 빼고)
    ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH VIRTUAL_ENV
      PATH="$(printf %s "$PATH" | tr : '\n' | grep -Ev '/(\.venv|venvs)/' | paste -sd:)"
      source /opt/ros/jazzy/setup.bash
      source "$REPO/amr_nav/ws/install/setup.bash"
      export ROS_DOMAIN_ID="$CN7_ROS_DOMAIN"
      "$@" )
}
MSGS="$REPO/amr_nav/ws/src/cn7_fleet_msgs"
if [ ! -f "$REPO/amr_nav/ws/install/setup.bash" ] || [ -n "$(find "$MSGS" -newer "$REPO/amr_nav/ws/install/setup.bash" -type f)" ]; then
    # action 메시지 cn7_fleet_msgs (처음 한 번, 메시지가 바뀌면 다시). venv의 python3를 피해 시스템 PATH로 빌드한다
    ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH VIRTUAL_ENV; export PATH=/usr/bin:/bin
      source /opt/ros/jazzy/setup.bash
      cd "$REPO/amr_nav/ws" && colcon build --base-paths src > "$LOG/colcon.log" 2>&1 )
fi
# AMR 1의 노드는 네임스페이스 /amr_1, TF는 /amr_1/tf (cn7_common/amr_topics.py, 2026-12-02)
NS=amr_1; NSR=(-r "__ns:=/$NS" -r /tf:=tf -r /tf_static:=tf_static)
ros ros2 launch "$REPO/amr_nav/launch/localization.launch.py" namespace:=$NS > "$LOG/nav2.log" 2>&1 & pids+=($!)
ros python3 "$REPO/amr_nav/mission.py" --ros-args "${NSR[@]}" -p use_sim_time:=true -p reset_state:=true > "$LOG/mission.log" 2>&1 & pids+=($!)
ros "$REPO/omnigraph/tools/cell_sequencer.sh" > "$LOG/sequencer.log" 2>&1 & pids+=($!)
ros ros2 topic echo /$NS/state std_msgs/msg/String > "$LOG/amr_state.log" 2>&1 & pids+=($!)
ros python3 "$REPO/amr_nav/lane_trace.py" record --out "$LOG/lane_trace.jsonl" --ros-args "${NSR[@]}" -p use_sim_time:=true > "$LOG/lane_trace.log" 2>&1 & pids+=($!)   # 레인 이탈 실측(정답 vs AMCL)
ros python3 "$REPO/amr_nav/cell_dispatcher.py" --ros-args -p use_sim_time:=true > "$LOG/dispatcher.log" 2>&1 & pids+=($!)
echo "action 서버 대기..."
for _ in $(seq 1 120); do grep -q "action 서버 준비" "$LOG/mission.log" 2>/dev/null && break; sleep 2; done
if [ -n "$WAIT" ]; then
    echo "주문 대기 중 (/cell/order). 보내기: amr_nav/cell_order.py CN7-001   끝: Ctrl+C"
    ros ros2 topic echo /cell/order_state std_msgs/msg/String > "$LOG/order_state.log" 2>&1 & pids+=($!)
    while :; do sleep 5; done
fi
# shellcheck disable=SC2086
ros python3 "$REPO/amr_nav/cell_order.py" $ORDERS 2>&1 | tee "$LOG/task.log"
if [ -n "$ISAAC" ]; then
    echo "Isaac 끝 대기 (charging → RESULT)..."
    for _ in $(seq 1 120); do grep -q "^RESULT" "$LOG/isaac.log" && break; sleep 2; done
    grep "^RESULT" "$LOG/isaac.log" || echo "RESULT 없음"
fi
grep -o "data: .*" "$LOG/amr_state.log" | tr '\n' ' '; echo
python3 "$REPO/amr_nav/lane_trace.py" report "$LOG/lane_trace.jsonl" | tee "$LOG/lane_trace.txt" || true
