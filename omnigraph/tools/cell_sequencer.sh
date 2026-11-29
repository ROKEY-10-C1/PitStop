#!/usr/bin/env bash
# 검증용 셀 시퀀서 실행 (시스템 ROS 2 Jazzy, domain 102 = 그래프 ROS2Context와 같음)
set -eo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-102}"
exec python3 "$HERE/cell_sequencer.py" "$@"
