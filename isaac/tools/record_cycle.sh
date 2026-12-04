#!/usr/bin/env bash
# 통합 셀 녹화 한 번에: Isaac(GUI, CN7_RECORD=1) → Play 확인 → AMR 노드·시퀀서 → 작업 보내기 → 녹화 저장 확인.
# 저장되면 AMR 노드는 정리하고 Isaac 창은 남겨 녹화를 실제 시간으로 반복 재생한다(창을 닫으면 끝).
#
#   isaac/tools/record_cycle.sh                 # 이 저장소 그대로(지금 main: 셀 입구 출발, amr_task.py auto)
#   isaac/tools/record_cycle.sh --rev f9a264a   # 그 커밋을 isaac/output/record/<커밋>에 worktree로 꺼내 녹화(main은 그대로)
#   isaac/tools/record_cycle.sh --isaac-only     # Isaac 녹화만(AMR 노드·시퀀서·작업은 다른 PC에서 띄움)
#   옵션: --max-s 1500 (녹화 상한, 시뮬 s)  --order CN7-001 (주문 방식 버전)  --in-slot 1 (auto 방식 버전)
#
# 버전에 services/amr/cell_order.py가 있으면 주문 방식(/cell/order, 충전 칸 출발), 없으면 amr_task.py auto로 보낸다.
# 녹화 파일은 이 저장소의 docs/replay/<날짜-시각>.npz, 로그는 isaac/output/record/logs/<시각>/ (git 제외).
# 도메인은 CN7_ROS_DOMAIN(기본 103). 장착 비전·판별 노드(pm2)가 같은 도메인에 떠 있어야 한다.
set -eo pipefail
SRC=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
REV=; MAXS=1500; ORDER=CN7-001; SLOT=1; ONLY=
while [ $# -gt 0 ]; do case "$1" in
    --rev) REV="$2"; shift;; --max-s) MAXS="$2"; shift;; --order) ORDER="$2"; shift;; --in-slot) SLOT="$2"; shift;; --isaac-only) ONLY=1;;
    -h|--help) sed -n 2,12p "$0"; exit 0;;
    *) echo "모르는 옵션: $1" >&2; exit 2;; esac; shift; done
DOMAIN="${CN7_ROS_DOMAIN:-103}"

# ---- 실행할 코드 폴더 ----
if [ -n "$REV" ]; then
    SHORT=$(git -C "$SRC" rev-parse --short "$REV")
    DIR="$SRC/isaac/output/record/$SHORT"
    if [ ! -d "$DIR" ]; then
        mkdir -p "$SRC/isaac/output/record"
        git -C "$SRC" worktree add --detach "$DIR" "$SHORT"
    fi
else
    DIR="$SRC"
fi
# 녹화 화면 맞춤이 옮겨진 장착 센서 모듈을 불러오게(6cd0242). 예전 커밋에는 이 수정이 없어 시작 직후 꺼진다
sed -i 's/from cell_runtime\.sensors import arrange_windows/from cell_runtime.mount.sensors import arrange_windows/' \
    "$DIR/isaac/capture_view.py"

LOG="$SRC/isaac/output/record/logs/$(date +%Y%m%d-%H%M%S)"; mkdir -p "$LOG"
echo "코드: $DIR ($(git -C "$DIR" log --oneline -1 | cut -c1-80))"
echo "도메인: $DOMAIN   로그: $LOG"

ros() {  # 시스템 ROS 2 Jazzy 환경에서 명령 하나 (venv python 제외)
    ( unset LD_LIBRARY_PATH PYTHONPATH AMENT_PREFIX_PATH VIRTUAL_ENV
      PATH="$(printf %s "$PATH" | tr : '\n' | grep -Ev '/(\.venv|venvs)/' | paste -sd:)"
      source /opt/ros/jazzy/setup.bash
      [ -f "$DIR/services/amr/ws/install/setup.bash" ] && source "$DIR/services/amr/ws/install/setup.bash"
      export ROS_DOMAIN_ID="$DOMAIN"
      "$@" )
}

NODES=
cleanup() {
    if [ -n "$NODES" ] && kill -0 "$NODES" 2>/dev/null; then
        echo "AMR 노드 정리..."
        kill -INT -- "-$NODES" 2>/dev/null || true
        for _ in $(seq 1 20); do kill -0 "$NODES" 2>/dev/null || break; sleep 1; done
        kill -TERM -- "-$NODES" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'echo "중단"; exit 130' INT TERM

# ---- 1. Isaac (GUI, 녹화) ----
CN7_ROS_DOMAIN="$DOMAIN" CN7_RECORD=1 CN7_RECORD_MAX_S="$MAXS" CN7_REPLAY_DIR="$SRC/docs/replay" \
    setsid bash -c 'cd "$1" && exec ./isaac/run.sh --build --gui --play' _ "$DIR" > "$LOG/isaac.log" 2>&1 &
ISAAC=$!
echo "Isaac 시작 (pid $ISAAC). 빌드·Play 대기..."
for i in $(seq 1 360); do
    if ! kill -0 "$ISAAC" 2>/dev/null; then
        echo "Isaac이 꺼졌다. 오류:"; grep -n -A6 "Traceback\|\[Error\].*py stderr" "$LOG/isaac.log" | tail -20; exit 1
    fi
    if ros timeout 4 ros2 topic echo --once /clock > /dev/null 2>&1; then break; fi
    [ "$i" = 360 ] && { echo "30분 안에 /clock이 안 나왔다 ($LOG/isaac.log)"; exit 1; }
    sleep 1
done
echo "Play 확인(/clock)."
if [ -n "$ONLY" ]; then
    echo "Isaac 녹화만: 다른 PC에서 run_cycle.sh --nodes-only --wait와 작업(amr_task.py auto --in-slot 1)을 띄운다(도메인 $DOMAIN)."
fi

# ---- 2. AMR 노드·시퀀서 ----
if [ -z "$ONLY" ]; then
mkdir -p "$LOG/amr"
CN7_ROS_DOMAIN="$DOMAIN" CN7_AMR_LOG="$LOG/amr" \
    setsid bash -c 'cd "$1" && exec ./services/amr/run_cycle.sh --nodes-only --wait' _ "$DIR" > "$LOG/nodes.log" 2>&1 &
NODES=$!
echo "AMR 노드 시작. mission action 서버 대기..."
for i in $(seq 1 240); do
    grep -qs "action 서버 준비" "$LOG"/amr/mission*.log && break
    kill -0 "$NODES" 2>/dev/null || { echo "AMR 노드가 꺼졌다 ($LOG/nodes.log)"; tail -20 "$LOG/nodes.log"; exit 1; }
    [ "$i" = 240 ] && { echo "8분 안에 mission 준비가 안 됐다 ($LOG/amr)"; exit 1; }
    sleep 2
done

# ---- 3. 작업 보내기 ----
if [ -f "$DIR/services/amr/cell_order.py" ]; then
    sleep 3                                   # 디스패처(/cell/order) 준비
    echo "주문 보내기: $ORDER"
    ( cd "$DIR" && ros python3 services/amr/cell_order.py "$ORDER" ) > "$LOG/task.log" 2>&1 &
else
    echo "작업 보내기: amr_task.py auto --in-slot $SLOT"
    ( cd "$DIR" && ros python3 services/amr/amr_task.py auto --in-slot "$SLOT" ) > "$LOG/task.log" 2>&1 &
fi

fi

# ---- 4. 녹화 저장 대기 ----
echo "공정 진행 중. 녹화 저장을 기다린다 (상한 시뮬 ${MAXS} s)..."
while :; do
    if grep -q "RECORD saved" "$LOG/isaac.log"; then
        grep "RECORD done\|RECORD saved" "$LOG/isaac.log"
        break
    fi
    if ! kill -0 "$ISAAC" 2>/dev/null; then
        echo "녹화 전에 Isaac이 꺼졌다:"; grep -n -A6 "Traceback" "$LOG/isaac.log" | tail -20; exit 1
    fi
    sleep 5
done
echo "녹화 끝. Isaac 창에서 실제 시간으로 반복 재생 중이다(창을 닫으면 끝)."
