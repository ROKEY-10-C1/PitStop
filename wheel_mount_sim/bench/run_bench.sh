#!/usr/bin/env bash
# 장착 반복 벤치 (2026-11-30, docs/troubleshooting/mount_errors.md 5절): 단독 장착 시험(mount_bench.py, 전륜 2대)을 시드만
# 바꿔 반복하고 오차 통계를 만든다. 메인 실행(run_fabric.sh, run.sh)과 공용 코드 기본값은 건드리지 않는다.
#
#   wheel_mount_sim/bench/run_bench.sh <이름> <시드 시작> <시드 끝> [--headless] [-j N]
#   -j N: 프로세스 N개 병렬(2026-11-30). 작업자 0만 GUI(같이 보기용), 나머지는 화면 없이. 결과는 단독 실행과 같다
#   예) STAGE=A: 정답 측정(잡음 0)      wheel_mount_sim/bench/run_bench.sh A 1 20
#       잡음 키우기:  MOUNT_CENTER_NOISE_MM=0.2 MOUNT_NOISE_DEG=0.3 wheel_mount_sim/bench/run_bench.sh B_c0.2 1 20
#
# 고정: 허브 스터드 12시·공차 0(config/fixed.json), 도킹 오차 없음, 캐리지 없음(베이스 고정).
# 랜덤(시드): 타이어 회전각(구멍 위치, cell.py가 시드마다 −180–180°), 측정 잡음.
# 인식: MOUNT_PERCEPTION=vision(정답 자세 + 잡음, 집기 위 카메라·허브 앞 2회). 비전 모델(C 단계)은 다음에 연결.
# 결과: wheel_mount_sim/bench/output/<이름>/{s<시드>.log, s<시드>/, cycles.csv, summary.md, *.png}
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"
NAME="$1"; A="$2"; B="$3"; shift 3
MODE="--gui"; JOBS=1
while [ $# -gt 0 ]; do
  case "$1" in --headless) MODE="--headless";; -j) JOBS="$2"; shift;; esac; shift
done
OUT="$HERE/output/$NAME"; mkdir -p "$OUT"
export MOUNT_FLAT_BELT="${MOUNT_FLAT_BELT:-1}"
export MOUNT_FIXED=0 MOUNT_PERCEPTION="${MOUNT_PERCEPTION:-vision}"
export CELL_CONFIG="${CELL_CONFIG:-$ROOT/wheel_mount_sim/config/fixed.json}"
export MOUNT_CENTER_NOISE_MM="${MOUNT_CENTER_NOISE_MM:-0}" MOUNT_NOISE_DEG="${MOUNT_NOISE_DEG:-0}"
env | grep -E "^(MOUNT_|CELL_CONFIG)" | sort > "$OUT/config.txt"
cd "$ROOT"
worker() {                                  # 작업자 w: 시드 A+w, A+w+JOBS, ...
  local w=$1 gui=""
  [ "$MODE" = "--gui" ] && [ "$w" = 0 ] && gui="--gui --close"
  for ((s=A+w; s<=B; s+=JOBS)); do
    [ -f "$OUT/s$s.log" ] && grep -q "^RESULT" "$OUT/s$s.log" && { echo "seed $s: 이미 있음"; continue; }
    t0=$(date +%s)
    video="--no-video"; [ "${BENCH_VIDEO:-0}" = 1 ] && video=""          # BENCH_VIDEO=1: 동영상 카메라(MOUNT_CAMS) 켬
    ~/isaacsim/python.sh wheel_mount_sim/mount_bench.py --seed "$s" $gui $video --out "$OUT/s$s" > "$OUT/s$s.log" 2>&1
    echo "seed $s: $(grep -o '^RESULT {[^}]*}' "$OUT/s$s.log" || echo 실패) $(( $(date +%s) - t0 ))s (작업자 $w)"
  done
}
T0=$(date +%s)
for ((w=0; w<JOBS; w++)); do worker $w & sleep 5; done   # 시작을 조금씩 어긋나게(셰이더 캐시·GPU 초기화 겹침 완화)
wait
echo "전체 $(( $(date +%s) - T0 ))s, 작업자 $JOBS"
python3 "$ROOT/wheel_mount_sim/analysis/mount_errors.py" "$OUT"/s*.log --out "$OUT" --label "$NAME"
