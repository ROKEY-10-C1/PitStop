#!/usr/bin/env bash
# 통합 셀 체결 파트 반복 시험. omnigraph/run.sh와 같은 환경으로 Isaac을 띄우고 bench.py가
# omnigraph/run_headless.py를 그대로 감싸 실행한다.
#   ./bench.sh --runs 10                 # 전륜(FL·FR) 10회, 헤드리스
#   ./bench.sh --runs 5 --corners all    # 전륜 → 재장전 → 후륜까지
#   ./bench.sh --gui --runs 1            # 창 띄워 보기
#   ./bench.sh --runs 1 --step-test --gains zeta1     # 관절 스텝 응답만(Gain Tuner와 같은 지표)
#   ./bench.sh --seeds=1,2,3 --gains zeta2              # 같은 시드로 게인 후보 비교
#   ./bench.sh --runs 5 --vision=off                    # 참값 체결(통합 셀 CN7_FASTEN_VISION=0과 같음)
#   ./bench.sh --compare=vision --runs 5 --corners all  # 같은 시드로 참값 ↔ 비전
#   ./bench.sh --sweep=car --runs 10 --jobs 3           # 같은 시드로 차 어긋남 조건(CAR_CONDITIONS)마다, Isaac 3개 동시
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
RUNS=5; AB=0; SEED_LIST=""; PASS=(); COMPARE=""; SWEEP=""; JOBS=1; DOMAIN=199
while [ $# -gt 0 ]; do
    case "$1" in
        --runs) RUNS="$2"; shift;;
        --runs=*) RUNS="${1#--runs=}";;
        --ab) AB=1;;
        --seeds=*) SEED_LIST="${1#--seeds=}";;
        --vision=on) export CN7_FASTEN_VISION=1;;
        --vision=off) export CN7_FASTEN_VISION=0;;
        --compare=vision) COMPARE=vision;;
        --sweep=car) SWEEP=car;;
        --jobs=*) JOBS="${1#--jobs=}";;
        --jobs) JOBS="$2"; shift;;
        --domain) DOMAIN="$2"; shift;;
        --domain=*) DOMAIN="${1#--domain=}";;
        --compare=*|--sweep=*|--vision=*) echo "알 수 없는 옵션: $1 (--compare=vision, --sweep=car, --vision=on|off)" >&2; exit 2;;
        *) PASS+=("$1");;
    esac
    shift
done

[[ "$JOBS" =~ ^[1-9]$ ]] || { echo "--jobs는 1~9" >&2; exit 2; }
export CN7_BENCH_JOBS="$JOBS"            # meta.json env에 남긴다(동시 실행이 렌더·시간에 준 영향을 구분)

# 차 어긋남 조건 "폴더 이름|bench.py 인자": 통합 셀 plant.seat_car와 같은 뜻(AMR 기준 dx 전진·dy 왼쪽, yaw).
# 통합 셀은 AMR 위 어긋남을 핀 틈 ±5 mm(omnigraph/cell_runtime/amr.py PIN_GAP)로 제한하고, 실제 도킹 오차는
# 0.02~0.77 mm였다(2026-12-02 로그 9건). ±5 mm까지가 셀 사양 안, ±10 mm는 여유 시험이다.
CAR_CONDITIONS=(
    "nominal|"
    "x+5|--car-offset-mm=5,0"
    "x-5|--car-offset-mm=-5,0"
    "y+5|--car-offset-mm=0,5"
    "y-5|--car-offset-mm=0,-5"
    "yaw+0.5|--car-yaw-deg=0.5"
    "combo|--car-offset-mm=5,-5 --car-yaw-deg=0.3"
    "x+10|--car-offset-mm=10,0"
    "y-10|--car-offset-mm=0,-10"
)

# 같은 시드 목록으로 조건마다 하위 폴더에 돌린다. 인자: "이름|env 대입 ...|bench.py 인자 ..." 들
run_conditions() {
    if [ -z "$SEED_LIST" ]; then
        SEED_LIST="$(python3 -c 'import random, sys; print(",".join(str(random.randrange(2**31)) for _ in range(int(sys.argv[1]))))' "$RUNS")"
    fi
    [[ "$SEED_LIST" =~ ^[0-9]+(,[0-9]+)*$ ]] || { echo "--seeds에는 쉼표로 구분한 정수 시드를 입력하세요." >&2; exit 2; }
    IFS=, read -r -a seeds <<< "$SEED_LIST"
    RUNS="${#seeds[@]}"
    printf '%s\n' "${seeds[@]}" > "$OUT/seeds.txt"
    : > "$OUT/conditions.txt"
    local spec name env extra
    for spec in "$@"; do
        echo "${spec%%|*}" >> "$OUT/conditions.txt"
        mkdir -p "$OUT/${spec%%|*}"
    done
    echo "조건 비교: $OUT (${#seeds[@]}개 시드 × $# 조건, 동시 $JOBS개)"
    local tasks=() i
    for i in $(seq 1 "$RUNS"); do                  # 시드 바깥 고리: 중간에 끊어도 조건 사이 표본 수가 고르다
        for spec in "$@"; do tasks+=("$i|$spec"); done
    done
    run_pool "${tasks[@]}"
    python3 "$BENCH/summarize.py" --conditions "$OUT" > "$OUT/summary.md"
    for spec in "$@"; do python3 "$BENCH/summarize.py" "$OUT/${spec%%|*}" > /dev/null || true; done
}

# 작업 "회|폴더 이름|env|bench.py 인자"를 JOBS개 Isaac에 나눠 돈다. 작업자 k는 ROS 도메인 DOMAIN+k, 폴더
# <폴더 이름>/w<k>(장면·로그·runs.jsonl을 작업자마다 따로)를 쓴다. 작업자 하나만이면 하위 폴더 없이 쓴다.
run_pool() {
    local tasks=("$@") k pids=()
    for k in $(seq 0 $((JOBS - 1))); do
        (
            local n=0 task i name env extra dir
            for task in "${tasks[@]}"; do
                if (( n++ % JOBS != k )); then continue; fi
                IFS='|' read -r i name env extra <<< "$task"
                dir="$OUT${name:+/$name}"
                (( JOBS == 1 )) || dir="$dir/w$((k + 1))"
                mkdir -p "$dir"
                echo "[${name:-run} w$((k + 1))] 회 $i/$RUNS, 시드 ${seeds[i-1]:-무작위}"
                # shellcheck disable=SC2086  (env·extra는 공백으로 나눈 대입·인자 목록)
                ( [ -z "$env" ] || export $env
                  run_trial "$dir" "$i" ${seeds[i-1]:+--seed "${seeds[i-1]}"} --domain $((DOMAIN + k)) $extra ) || true
            done
        ) &
        pids+=($!)
        sleep ${BENCH_STAGGER_S:-20}                                   # Isaac 시작(셰이더·확장 로드)이 겹치지 않게
    done
    for k in "${pids[@]}"; do wait "$k" || true; done
}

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

if [ -n "$COMPARE" ]; then
    run_conditions "truth|CN7_FASTEN_VISION=0|" "vision|CN7_FASTEN_VISION=1|"
elif [ -n "$SWEEP" ]; then
    specs=()
    for c in "${CAR_CONDITIONS[@]}"; do specs+=("${c%%|*}||${c#*|}"); done
    run_conditions "${specs[@]}"
elif (( AB )); then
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
    echo "결과: $OUT ($RUNS회, 동시 $JOBS개)"
    tasks=()
    for i in $(seq 1 "$RUNS"); do tasks+=("$i|||"); done
    run_pool "${tasks[@]}"
    python3 "$BENCH/summarize.py" "$OUT" > /dev/null
fi
echo "요약: $OUT/summary.md"
exit "${status:-0}"
