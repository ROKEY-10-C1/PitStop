#!/usr/bin/env bash
# 장착 시험 셀 반복(2026-12-01): wheel_mount_sim/mount_test.py(통합 셀 장면, 장착 구간만, 실제 센서)를 시드만 바꿔 돌린다.
# AMR 이송·체결은 없다. 1회(전륜 두 대) 약 100 s. 결과 요약은 같은 폴더의 summarize.py.
#
#   wheel_mount_sim/bench/run_mount_test.sh <이름> <시드 시작> <시드 끝> [-j N] [--headless]
#   작업자 0은 GUI로 띄운다(같이 보기용, 2026-12-01 사용자). --headless면 모두 화면 없이
#   예) 허브 설계값 오차 없이:  MOUNT_HUB_NOMINAL_MM=0 MOUNT_HUB_NOMINAL_DEG=0 MOUNT_HUB_NOMINAL_PHASE_DEG=0 \
#           wheel_mount_sim/bench/run_mount_test.sh nom0 1 10 -j 3
# 설정은 통합 셀 Fabric 실행기(run_fabric.sh)와 같다: MOUNT_FIXED=1, 평벨트, fast.json. 프로세스마다 PhysX 스레드 8.
# 결과: wheel_mount_sim/bench/output/<이름>/{s<시드>.log, s<시드>/events.jsonl, summary.txt}
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"; ROOT="$(cd "$HERE/../.." && pwd)"
NAME="$1"; A="$2"; B="$3"; shift 3
JOBS=1; GUI0=1
while [ $# -gt 0 ]; do
  case "$1" in -j) JOBS="$2"; shift;; --headless) GUI0=0;; esac; shift
done
OUT="$HERE/output/$NAME"; mkdir -p "$OUT"
export MOUNT_FIXED="${MOUNT_FIXED:-1}" MOUNT_FLAT_BELT=1
export CELL_CONFIG="${CELL_CONFIG:-$ROOT/wheel_mount_sim/config/fast.json}"
export CN7_PHYSX_THREADS="${CN7_PHYSX_THREADS:-8}"
env | grep -E "^(MOUNT_|CELL_CONFIG|CN7_)" | sort > "$OUT/config.txt"
cd "$ROOT"
worker() {                                  # 작업자 w: 시드 A+w, A+w+JOBS, ...
  local w=$1 gui=""
  [ "$GUI0" = 1 ] && [ "$w" = 0 ] && gui="--gui"
  for ((s=A+w; s<=B; s+=JOBS)); do
    [ -f "$OUT/s$s.log" ] && grep -q "^RESULT" "$OUT/s$s.log" && { echo "seed $s: 이미 있음"; continue; }
    t0=$(date +%s)
    timeout 900 ~/isaacsim/python.sh wheel_mount_sim/mount_test.py --seed "$s" $gui --out "$OUT/s$s" > "$OUT/s$s.log" 2>&1
    echo "seed $s: $(grep -o '^RESULT {[^}]*}' "$OUT/s$s.log" || echo 실패) $(( $(date +%s) - t0 ))s (작업자 $w)"
  done
}
T0=$(date +%s)
for ((w=0; w<JOBS; w++)); do worker $w & sleep 5; done
wait
echo "전체 $(( $(date +%s) - T0 ))s, 작업자 $JOBS"
python3 "$HERE/summarize.py" "$OUT" | tee "$OUT/summary.txt"
