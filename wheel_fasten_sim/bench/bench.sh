#!/usr/bin/env bash
# 통합 셀 체결 파트 반복 시험. omnigraph/run.sh와 같은 환경으로 Isaac을 띄우고 bench.py가
# omnigraph/run_headless.py를 그대로 감싸 실행한다.
#   ./bench.sh --runs 10                 # 전륜(FL·FR) 10회, 헤드리스
#   ./bench.sh --runs 5 --corners all    # 전륜 → 재장전 → 후륜까지
#   ./bench.sh --gui --runs 1            # 창 띄워 보기
#   ./bench.sh --runs 1 --step-test --gains zeta1     # 관절 스텝 응답만(Gain Tuner와 같은 지표)
#   ./bench.sh --seeds=1,2,3 --gains zeta2              # 같은 시드로 게인 후보 비교
# 결과: results/<시각>[-label]/ (meta.json, runs.jsonl, summary.md, isaac.log)
set -euo pipefail
BENCH="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MAP="$(cd "$BENCH/../.." && pwd)"
ISAAC="${ISAAC_SIM:-$HOME/isaacsim}"
LIB="$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib"
[ -d "$LIB" ] || { echo "ROS2 브리지 lib 없음: $LIB" >&2; exit 1; }
[ -f "$MAP/omnigraph/run_headless.py" ] || { echo "map 저장소 없음: $MAP" >&2; exit 1; }
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH
export ROS_DISTRO=jazzy RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export LD_LIBRARY_PATH="$LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONUNBUFFERED=1
export CELL_CONFIG="${CELL_CONFIG:-$MAP/wheel_mount_sim/config/fixed.json}"
export CN7_OUTLET_INSPECT=0            # 배출구 판별 끔: 체결만 본다(판별이 B1 타이어를 숨기는 일도 없앤다)
export CN7_VISION_REMOTE=0             # 동일한 계산을 Isaac에서 실행해 외부 비전 노드와 분리
export CN7_FASTEN_VISION=1
STAMP="$(date +%Y%m%d-%H%M%S)"
RESULTS="$BENCH/results"
mkdir -p "$RESULTS"
for a in "$@"; do
    case "$a" in --label=*) label="${a#--label=}"; STAMP="$STAMP-${label//\//_}";; esac
done
OUT="$(mktemp -d "$RESULTS/$STAMP-XXXXXX")"
# 회마다 Isaac을 새로 띄운다(같은 프로세스에서 Stop → Play하면 Isaac이 죽는 경우가 있었다).
RUNS=5; AB=0; SEED_LIST=""; PASS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --runs) RUNS="$2"; shift;;
        --runs=*) RUNS="${1#--runs=}";;
        --ab) AB=1;;
        --seeds=*) SEED_LIST="${1#--seeds=}";;
        *) PASS+=("$1");;
    esac
    shift
done

run_trial() {
    local dir="$1" i="$2" status=0
    shift 2
    CN7_OUT_DIR="$dir" CN7_FASTEN_LOG="$dir/fasten.jsonl" "$ISAAC/python.sh" "$BENCH/bench.py" --map "$MAP" --out "$dir" \
        --runs "$RUNS" --run-index "$i" "${PASS[@]}" "$@" >> "$dir/isaac.log" 2>&1 || status=$?
    if (( status != 0 )); then
        echo "BENCH 회 $i: Isaac 종료 코드 $status" | tee -a "$dir/isaac.log"
    fi
    grep -E "^BENCH 회 $i |^BENCH 오류" "$dir/isaac.log" | tail -2 || true
    return "$status"
}

has_trial_record() {
    python3 -c 'import json
from pathlib import Path
import sys

path = Path(sys.argv[1]) / "runs.jsonl"
if path.is_file():
    with path.open() as rows:
        if any(json.loads(row)["run"] == int(sys.argv[2]) for row in rows):
            sys.exit(0)
sys.exit(1)' "$1" "$2"
}

if (( AB )); then
    SEED_LIST="${SEED_LIST:-1962232844,50699728,818583811}"
    if [[ ! "$SEED_LIST" =~ ^[0-9]+(,[0-9]+)*$ ]]; then
        echo "--seeds에는 쉼표로 구분한 정수 시드를 입력하세요." >&2
        exit 2
    fi
    IFS=, read -r -a seeds <<< "$SEED_LIST"
    mkdir -p "$OUT/baseline" "$OUT/recovery"
    printf '%s\n' "${seeds[@]}" > "$OUT/seeds.txt"
    RUNS="${#seeds[@]}"
    export CN7_FASTEN_VISION=1 CN7_HEADLESS_VIEW=0 CN7_VISION_SAVE_RECOVERED=1
    echo "A/B 결과: $OUT ($RUNS개 시드, 기준·재검출 각 $RUNS회)"
    for i in $(seq 1 "$RUNS"); do
        seed="${seeds[i-1]}"
        for condition in baseline recovery; do
            mode=off
            [[ "$condition" != recovery ]] || mode=on
            echo "[$condition] 회 $i, 시드 $seed"
            if ! run_trial "$OUT/$condition" "$i" --seed "$seed" --depth-recovery "$mode" &&
               ! has_trial_record "$OUT/$condition" "$i"; then
                echo "[$condition] 시드 $seed 재시도 1회"
                run_trial "$OUT/$condition" "$i" --seed "$seed" --depth-recovery "$mode" || true
            fi
        done
    done
    python3 "$BENCH/summarize.py" --ab "$OUT" > "$OUT/summary.md"
else
    seeds=()
    if [ -n "$SEED_LIST" ]; then                 # --seeds=a,b,c: 회 i가 i번째 시드(게인 후보 비교용)
        [[ "$SEED_LIST" =~ ^[0-9]+(,[0-9]+)*$ ]] || { echo "--seeds에는 쉼표로 구분한 정수 시드를 입력하세요." >&2; exit 2; }
        IFS=, read -r -a seeds <<< "$SEED_LIST"
        RUNS="${#seeds[@]}"
        printf '%s\n' "${seeds[@]}" > "$OUT/seeds.txt"
    fi
    echo "결과: $OUT ($RUNS회)"
    status=0
    for i in $(seq 1 "$RUNS"); do
        if (( ${#seeds[@]} )); then
            run_trial "$OUT" "$i" --seed "${seeds[i-1]}" || status=1
        else
            run_trial "$OUT" "$i" || status=1
        fi
    done
    python3 "$BENCH/summarize.py" "$OUT" > /dev/null
fi
echo "요약: $OUT/summary.md"
exit "${status:-0}"
