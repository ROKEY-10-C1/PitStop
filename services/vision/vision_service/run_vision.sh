#!/usr/bin/env bash
# 손목 카메라 비전 노드(체결 D455·장착 D405) 실행. 인식 PC(이 노트북 10.10.0.4)에서 띄운다.
#   bash services/vision/vision_service/run_vision.sh
# venv는 타이어 판별과 같은 <저장소>/venvs/judge(opencv·scipy·numpy 1.26, 시스템 rclpy). 도메인은 CN7_ROS_DOMAIN → 셸 값 → 103 순, RMW는 셸 값을 쓴다.
set -eo pipefail
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
VENV=${CN7_JUDGE_VENV:-$REPO/venvs/judge}
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DOMAIN_ID="${CN7_ROS_DOMAIN:-${ROS_DOMAIN_ID:-103}}"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION venv=$VENV"
if [ ! -x "$VENV/bin/python" ]; then
  echo "venv가 없다: $VENV (bash services/vision/tire_judge/setup_judge.sh)" >&2
  exit 1
fi
cd "$REPO"
exec "$VENV/bin/python" -m services.vision.vision_service.node "$@"
