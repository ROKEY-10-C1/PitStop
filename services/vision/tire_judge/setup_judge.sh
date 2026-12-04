#!/usr/bin/env bash
# 판별 노드용 venv를 만든다(아이작 PC·관제 PC 어디서든). 한 번만 실행한다.
#   bash services/vision/tire_judge/setup_judge.sh
#   CN7_JUDGE_VENV=/path/to/venv bash services/vision/tire_judge/setup_judge.sh
#   CN7_JUDGE_MODEL_SRC=~/anomaly_data/bench512/patchcore/export/weights/torch/model.pt \
#     bash services/vision/tire_judge/setup_judge.sh
# - anomalib는 모델을 내보낸 버전(2.7.1)과 같아야 model.pt를 읽는다.
# - --system-site-packages로 만들어 rclpy(시스템 ROS)를 venv에서 볼 수 있게 한다.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
VENV=${CN7_JUDGE_VENV:-$REPO/venvs/judge}
MODEL=${CN7_JUDGE_MODEL:-$REPO/services/vision/tire_judge/models/patchcore/model.pt}

"${CN7_PYTHON:-python3}" -m venv --system-site-packages "$VENV"
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q -r "$REPO/venvs/requirements-judge.txt"
"$VENV/bin/python" -c "import torch, anomalib; print('OK torch', torch.__version__, 'cuda', torch.cuda.is_available(), 'anomalib', anomalib.__version__)"

# 모델은 git에 없다. source를 주면 그 자리로 복사한다(주지 않으면 run_judge.sh에서 경로를 지정).
if [ -n "${CN7_JUDGE_MODEL_SRC:-}" ]; then
  mkdir -p "$(dirname "$MODEL")"
  cp "$CN7_JUDGE_MODEL_SRC" "$MODEL"
  echo "모델 복사: $MODEL"
else
  echo "모델은 실행할 때 CN7_JUDGE_MODEL로 지정하거나 $MODEL 에 두면 된다"
fi
