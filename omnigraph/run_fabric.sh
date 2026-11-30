#!/usr/bin/env bash
# run.sh와 같지만 PhysX 결과를 USD 대신 Fabric으로만 넘긴다(omni.physx.fabric, USD writeback 끔).
# 매 물리 스텝 모든 몸체 자세를 USD에 쓰는 비용을 빼서 실제 시간에 가깝게 돌리는지 비교하는 시험용.
#   CN7_START=B CN7_ROS_DOMAIN=177 ./omnigraph/run_fabric.sh --build --gui --play
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export CN7_FABRIC=1
exec "$HERE/run.sh" "$@"
