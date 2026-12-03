import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
for _p in (REPO, REPO / "isaac"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

def test_monitor_boxed_draws_red_frame():
    from tire_station.monitor import boxed
    img = np.zeros((100, 100, 3), np.uint8)
    out = boxed(img, [.4, .4, .6, .6], pad=0.0, width=2)
    assert tuple(out[40, 50]) == (230, 40, 40) and tuple(out[50, 50]) == (0, 0, 0)
    assert img.max() == 0                       # 원본은 그대로
    assert tuple(boxed(img, None, width=2)[0, 0]) == (230, 40, 40)

