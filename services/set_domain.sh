#!/usr/bin/env bash
# ROS 도메인을 바꿔 pm2 서비스(collector·vision·judge·관제)를 다시 띄운다. 사용: services/set_domain.sh 104
# Isaac 셀은 `CN7_ROS_DOMAIN=104 isaac/run.sh --build ...`, 사이클은 `CN7_ROS_DOMAIN=104 services/amr/run_cycle.sh`로 같은 번호를 쓴다.
set -e
D="${1:?도메인 번호를 준다 (예: 104)}"
cd "$(dirname "$0")"
export CN7_ROS_DOMAIN="$D"
pm2 delete cell-collector cn7-vision tire-judge cn7-tower 2>/dev/null || true
pm2 start collectors/ecosystem.config.js
[ -f control_tower/ecosystem.config.js ] && pm2 start control_tower/ecosystem.config.js || true
pm2 save
echo "pm2 서비스를 도메인 $D 로 띄웠다. 점검: ROS_DOMAIN_ID=$D ros2 node list --no-daemon"
