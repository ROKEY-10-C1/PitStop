#!/usr/bin/env bash
# 판별 노드 실행. venv·모델·ROS 설정·도메인을 환경변수로 바꿀 수 있다.
#   bash services/vision/tire_judge/run_judge.sh                 # YOLO 결함 검출(기본, models/yolo11s_mapcap3)
#   CN7_JUDGE_BACKEND=anomalib bash services/vision/tire_judge/run_judge.sh   # PatchCore 이상 탐지
#   CN7_JUDGE_DOMAIN=103 bash services/vision/tire_judge/run_judge.sh --threshold 0.55
#   STUB=1 bash services/vision/tire_judge/run_judge.sh --reject-ids car1/FL#0   # 모델 없이 통신만 시험
set -eo pipefail
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
VENV=${CN7_JUDGE_VENV:-$REPO/venvs/judge}
ROS_SETUP=${CN7_ROS_SETUP:-/opt/ros/jazzy/setup.bash}
BACKEND=${CN7_JUDGE_BACKEND:-yolo}
if [ "$BACKEND" = "yolo" ]; then
  MODEL=${CN7_JUDGE_MODEL:-$REPO/services/vision/tire_judge/models/yolo11s_mapcap3/weights/best.pt}
else
  MODEL=${CN7_JUDGE_MODEL:-$REPO/services/vision/tire_judge/models/patchcore/model.pt}
fi
[ -n "${STUB:-}" ] && BACKEND=stub

# shellcheck disable=SC1090
source "$ROS_SETUP"
# 그래프가 CN7_ROS_DOMAIN으로 빌드됐다면 같은 값을 써야 한다. 없으면 셸 값(없으면 103)을 쓴다.
if [ -n "${CN7_ROS_DOMAIN:-}" ]; then
  export ROS_DOMAIN_ID="$CN7_ROS_DOMAIN"
elif [ -n "${CN7_JUDGE_DOMAIN:-}" ]; then
  export ROS_DOMAIN_ID="$CN7_JUDGE_DOMAIN"
else
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-103}"
fi
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

# venv에 system-site-packages가 없어도 rclpy를 찾게 한다(기존 venv도 그대로 동작).
ROS_PY=$(python3 -c 'import os, rclpy; print(os.path.dirname(os.path.dirname(rclpy.__file__)))' 2>/dev/null || true)
export PYTHONPATH="$REPO${ROS_PY:+:$ROS_PY}${PYTHONPATH:+:$PYTHONPATH}"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION backend=$BACKEND"
cd "$REPO"

if [ "$BACKEND" = "stub" ]; then
  exec python3 -m services.vision.tire_judge.judge_node --backend stub "$@"
fi

if [ ! -x "$VENV/bin/python" ]; then
  echo "판별 venv가 없다: $VENV (bash services/vision/tire_judge/setup_judge.sh)" >&2
  exit 1
fi
if [ ! -f "$MODEL" ]; then
  echo "모델 파일이 없다: $MODEL (CN7_JUDGE_MODEL로 지정)" >&2
  exit 1
fi
export TRUST_REMOTE_CODE=1      # anomalib가 내보낸 model.pt(우리가 학습한 것)를 읽을 때 필요
exec "$VENV/bin/python" -m services.vision.tire_judge.judge_node --backend "$BACKEND" --model "$MODEL" "$@"
