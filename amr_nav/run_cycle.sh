#!/usr/bin/env bash
# AMR ROS 구동 한 사이클 (Isaac PC, 2026-12-01): Isaac + Nav2 AMCL + mission.py + 셀 시퀀서
# → amr_task.py auto (bring → discharge). 로그는 $CN7_AMR_LOG(기본 ~/cn7_amr_logs/cycle_<시각>/).
#   amr_nav/run_cycle.sh [--no-build] [--t-max 600]
#   amr_nav/run_cycle.sh --nodes-only   # Isaac 앱으로 셀을 이미 열어 Play함: 지도 쪽 노드·시퀀서만 띄우고 한 사이클
# 도메인: CN7_ROS_DOMAIN(기본 102). 셀·시퀀서·판별·비전·collector·모니터 모두 102로 통일(2026-12-02).
# Isaac은 내장 Jazzy(omnigraph/run.sh), 나머지는 시스템 ROS 2 Jazzy — 프로세스마다 환경을 따로 연다.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD=--build; TMAX=600; ISAAC=1
while [ $# -gt 0 ]; do case "$1" in --no-build) BUILD=;; --t-max) TMAX="$2"; shift;; --nodes-only) ISAAC=;; esac; shift; done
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

ros() {  # 시스템 ROS 2 Jazzy 환경에서 명령 하나
    ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH
      source /opt/ros/jazzy/setup.bash
      source "$REPO/amr_nav/ws/install/setup.bash"
      export ROS_DOMAIN_ID="$CN7_ROS_DOMAIN"
      "$@" )
}
if [ ! -f "$REPO/amr_nav/ws/install/setup.bash" ]; then     # action 메시지 cn7_fleet_msgs (처음 한 번)
    ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH; source /opt/ros/jazzy/setup.bash
      cd "$REPO/amr_nav/ws" && colcon build > "$LOG/colcon.log" 2>&1 )
fi
ros ros2 launch "$REPO/amr_nav/launch/localization.launch.py" > "$LOG/nav2.log" 2>&1 & pids+=($!)
ros python3 "$REPO/amr_nav/mission.py" --ros-args -p use_sim_time:=true -p reset_state:=true > "$LOG/mission.log" 2>&1 & pids+=($!)
ros "$REPO/omnigraph/tools/cell_sequencer.sh" > "$LOG/sequencer.log" 2>&1 & pids+=($!)
ros ros2 topic echo /amr/state std_msgs/msg/String > "$LOG/amr_state.log" 2>&1 & pids+=($!)
ros python3 "$REPO/amr_nav/lane_trace.py" record --out "$LOG/lane_trace.jsonl" --ros-args -p use_sim_time:=true > "$LOG/lane_trace.log" 2>&1 & pids+=($!)   # 레인 이탈 실측(정답 vs AMCL)
echo "action 서버 대기..."
for _ in $(seq 1 120); do grep -q "action 서버 준비" "$LOG/mission.log" 2>/dev/null && break; sleep 2; done
ros python3 "$REPO/amr_nav/amr_task.py" auto --in-slot 1 2>&1 | tee "$LOG/task.log"
if [ -n "$ISAAC" ]; then
    echo "Isaac 끝 대기 (charging → RESULT)..."
    for _ in $(seq 1 120); do grep -q "^RESULT" "$LOG/isaac.log" && break; sleep 2; done
    grep "^RESULT" "$LOG/isaac.log" || echo "RESULT 없음"
fi
grep -o "data: .*" "$LOG/amr_state.log" | tr '\n' ' '; echo
python3 "$REPO/amr_nav/lane_trace.py" report "$LOG/lane_trace.jsonl" | tee "$LOG/lane_trace.txt" || true
