from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))


def test_yolo_square_box():
    from services.vision.tire_judge.train_yolo import square_box
    # 1920x1080 가운데(420~1500) 안의 박스 -> 정사각형 좌표
    b = square_box(0.5, 0.5, 0.1, 0.1, 1920, 1080)
    assert b == pytest.approx((0.5, 0.5, 192 / 1080, 0.1))
    assert square_box(0.05, 0.5, 0.05, 0.1, 1920, 1080) is None     # 왼쪽 밖
