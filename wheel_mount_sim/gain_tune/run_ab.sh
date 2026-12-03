#!/usr/bin/env bash
# 장착 팔 게인 A/B 반복(2026-12-02): mount_ab.py(통합 셀 장면, 장착 구간만, 실제 센서)를 시드만 바꿔 돈다.
# 1회 = 전륜 두 대(FL·FR). 시드 1..10 → 20회(장착 벤치 기준). 작업자 0은 GUI로 띄운다(같이 보기용).
#
#   wheel_mount_sim/gain_tune/run_ab.sh <이름> <후보|base> <시드 시작> <시드 끝> [-j N] [--gains FILE] [--ff] [--accel] [--headless]
#   예) wheel_mount_sim/gain_tune/run_ab.sh ab_base base 1 10 -j 3
#       wheel_mount_sim/gain_tune/run_ab.sh ab_z1 zeta1 1 10 -j 3 --gains wheel_mount_sim/gain_tune/output/candidates.json
# 결과: wheel_mount_sim/gain_tune/output/<이름>/{s<시드>.log, s<시드>/events.jsonl}; 요약은 summarize_ab.py
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"
NAME="$1"; CAND="$2"; A="$3"; B="$4"; shift 4
JOBS=1; GUI0=1; GAINS=""; FF=""
while [ $# -gt 0 ]; do
  case "$1" in -j) JOBS="$2"; shift;; --gains) GAINS="$(realpath "$2")"; shift;; --headless) GUI0=0;; --ff) FF="$FF --ff";; --accel) FF="$FF --accel";; esac; shift
done
OUT="$HERE/output/$NAME"; mkdir -p "$OUT"
export CN7_PHYSX_THREADS="${CN7_PHYSX_THREADS:-8}"
{ echo "cand=$CAND ff=$FF gains=$GAINS seeds=$A..$B jobs=$JOBS"; git -C "$ROOT" rev-parse --short HEAD; } > "$OUT/config.txt"
cd "$ROOT"
worker() {                                  # 작업자 w: 시드 A+w, A+w+JOBS, ...
  local w=$1 gui="" g=""
  [ "$GUI0" = 1 ] && [ "$w" = 0 ] && gui="--gui"
  [ -n "$GAINS" ] && g="--gains $GAINS"
  for ((s=A+w; s<=B; s+=JOBS)); do
    [ -f "$OUT/s$s.log" ] && grep -q "^RESULT" "$OUT/s$s.log" && { echo "seed $s: 이미 있음"; continue; }
    t0=$(date +%s)
    timeout 900 ~/isaacsim/python.sh wheel_mount_sim/gain_tune/mount_ab.py --seed "$s" $gui --cand "$CAND" $g $FF \
      --out "$OUT/s$s" > "$OUT/s$s.log" 2>&1
    echo "seed $s: $(grep -o '^RESULT {[^}]*}' "$OUT/s$s.log" || echo 실패) $(( $(date +%s) - t0 ))s (작업자 $w)"
  done
}
T0=$(date +%s)
for ((w=0; w<JOBS; w++)); do worker $w & sleep 5; done
wait
echo "전체 $(( $(date +%s) - T0 ))s, 작업자 $JOBS"
