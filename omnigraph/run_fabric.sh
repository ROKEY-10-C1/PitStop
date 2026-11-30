#!/usr/bin/env bash
# run.sh와 같지만 PhysX 결과를 USD 대신 Fabric으로만 넘긴다(omni.physx.fabric, USD writeback 끔).
# 매 물리 스텝 모든 몸체 자세를 USD에 쓰는 비용을 빼서 실제 시간에 가깝게 돌리는지 비교하는 시험용.
#   CN7_START=B CN7_ROS_DOMAIN=177 ./omnigraph/run_fabric.sh --build --gui --play
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export CN7_FABRIC=1
# 속도 설정은 이 실행기에서만(USD 실행기 run.sh는 그대로). 물리 결과는 바꾸지 않는 것만 둔다.
export CN7_PHYSX_THREADS="${CN7_PHYSX_THREADS:-16}"     # PhysX CPU 작업 스레드(이 PC 24코어)
# AMR 셀 밖 이동(운동학, 물리 무관): 실제 사양(1.0/0.56 m/s, 리프트 0.05)보다 빠르게 — 사이클 시간 단축용
export CN7_AMR_SPEED_X="${CN7_AMR_SPEED_X:-3.0}" CN7_AMR_SPEED_Y="${CN7_AMR_SPEED_Y:-2.0}"
export CN7_AMR_YAW="${CN7_AMR_YAW:-1.5}" CN7_AMR_LIFT="${CN7_AMR_LIFT:-0.2}"
export CN7_TWO_AMR="${CN7_TWO_AMR:-1}"                    # AMR 두 대(1번 셀 입구 시작, 2번 입고 칸 2 → 입구 대기)
exec "$HERE/run.sh" "$@"
