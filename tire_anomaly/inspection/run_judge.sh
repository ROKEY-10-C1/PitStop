#!/usr/bin/env bash
# 판별 노드 실행(관제 PC). ROS_DOMAIN_ID·RMW는 지금 터미널 설정(ros_set, ~/.bashrc: 177, fastrtps)을 물려받는다.
#   bash tire_anomaly/inspection/run_judge.sh                 # PatchCore 모델
#   bash tire_anomaly/inspection/run_judge.sh --threshold 0.55
#   STUB=1 bash tire_anomaly/inspection/run_judge.sh --reject-ids car1/FL#0   # 모델 없이 통신만 시험
set -eo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
VENV=${CN7_JUDGE_VENV:-$HOME/.cn7/judge_venv}
MODEL=${CN7_JUDGE_MODEL:-$REPO/tire_anomaly/models/patchcore/model.pt}
source /opt/ros/jazzy/setup.bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} RMW=${RMW_IMPLEMENTATION:-default}"
cd "$REPO"
if [ -n "${STUB:-}" ]; then
  exec python3 -m tire_anomaly.inspection.judge_node --backend stub "$@"
fi
export TRUST_REMOTE_CODE=1      # anomalib가 내보낸 model.pt(우리가 학습한 것)를 읽을 때 필요
exec "$VENV/bin/python" -m tire_anomaly.inspection.judge_node --backend anomalib --model "$MODEL" "$@"
