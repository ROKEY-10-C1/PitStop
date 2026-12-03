import os
import sys

sys.path[:0] = [os.path.join(os.path.dirname(__file__), ".."), os.path.join(os.path.dirname(__file__), "..", "..", "..", "..")]
from api.analysis import _rank, _robust  # noqa: E402


def test_rank_ties_get_average():
    assert _rank([10, 20, 20, 5]) == [1.0, 2.5, 2.5, 0.0]


def test_robust_ignores_single_outlier():
    xs = [1, 2, 3, 4, 5, 6, 7, 50]
    ys = [10, 12, 14, 16, 18, 20, 22, 1000]       # 마지막 하나가 크게 튄 실행(예: 1080 s 출고)
    r, slope, n = _robust(xs, ys)
    assert n == 8 and r == 1.0 and abs(slope - 2.0) < 1e-9     # 보통 최소제곱 기울기는 약 20이 된다


def test_robust_needs_three_points():
    assert _robust([1, None, 2], [1, 2, None]) == (None, None, 1)
