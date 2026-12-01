#!/usr/bin/env bash
# 관제 PC(10.10.0.4)에 판별 노드용 venv를 만든다. 한 번만 실행한다.
#   bash tire_anomaly/inspection/setup_judge.sh
# - anomalib는 Isaac PC에서 모델을 내보낸 버전(2.7.1)과 같아야 model.pt를 읽는다.
# - rclpy는 venv에 넣지 않는다. 실행할 때 /opt/ros/jazzy를 source해서 쓴다(같은 Python 3.12).
set -euo pipefail
VENV=${CN7_JUDGE_VENV:-$HOME/.cn7/judge_venv}
python3 -m venv "$VENV"
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q torch torchvision --index-url https://download.pytorch.org/whl/cu128
"$VENV/bin/pip" install -q "anomalib==2.7.1" pillow
"$VENV/bin/python" -c "import torch, anomalib; print('OK torch', torch.__version__, 'cuda', torch.cuda.is_available(), 'anomalib', anomalib.__version__)"
