#!/usr/bin/env bash
# 판별 노드용 venv를 만든다(아이작 PC·관제 PC 어디서든). 한 번만 실행한다.
#   bash services/vision/tire_judge/setup_judge.sh
#   CN7_JUDGE_VENV=/path/to/venv bash services/vision/tire_judge/setup_judge.sh
# - --system-site-packages로 만들어 rclpy(시스템 ROS)를 venv에서 볼 수 있게 한다.
# - 판별 모델(models/yolo11s_all8)은 git에 있어 따로 복사하지 않는다.
set -euo pipefail
REPO=$(cd "$(dirname "$0")/../../.." && pwd)
VENV=${CN7_JUDGE_VENV:-$REPO/venvs/judge}

"${CN7_PYTHON:-python3}" -m venv --system-site-packages "$VENV"
"$VENV/bin/pip" install -q --upgrade pip
"$VENV/bin/pip" install -q -r "$REPO/venvs/requirements-judge.txt"
"$VENV/bin/python" -c "import numpy, cv2, scipy, torch, ultralytics; assert numpy.__version__ < \"2\", numpy.__version__; print('OK torch', torch.__version__, 'cuda', torch.cuda.is_available(), 'ultralytics', ultralytics.__version__)"
