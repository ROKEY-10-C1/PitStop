import math
import random
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for _p in (REPO, REPO / "isaac"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from tire_station.map_defects import NUISANCES, Geometry, Surface, defect_parts, nuisance_parts, plan

KINDS = ("scratch", "hole", "wrong_material", "wheel_scratch", "wheel_hole", "crack", "foreign_object", "wheel_corrosion")


def _geo():
    # 평평한 고무 옆면(z 0.10) 링 r 0.21~0.31
    pts = [(r * math.cos(a), r * math.sin(a), 0.10) for r in [0.21 + 0.002 * k for k in range(51)]
           for a in [0.1 * j for j in range(63)]]
    return Geometry(0.2032, 0.3165, 0.165, Surface(pts))


def test_defects_vary_and_stay_on_their_surface():
    geo = _geo()
    for kind in KINDS:
        sizes = set()
        for seed in range(20):
            parts = defect_parts(kind, geo, random.Random(seed))
            assert parts
            for _, (pts, counts, idx), rgb in parts:
                assert sum(counts) == len(idx) and max(idx) < len(pts)
                rs = [math.hypot(x, y) for x, y, _ in pts]
                if kind in ("wheel_scratch", "wheel_hole", "wheel_corrosion"):
                    assert min(rs) > geo.flange[0] - 0.012 and max(rs) < geo.flange[1] + 0.012
                    assert all(abs(z - geo.flange_z) < 1e-9 for *_, z in pts)
                else:
                    assert min(rs) > geo.rubber[0] - 0.03 and max(rs) < geo.rubber[1] + 0.03
                    assert all(z > 0.10 for *_, z in pts)          # 고무 위에 뜬다
                sizes.add(round(max(rs) - min(rs), 3))
        assert len(sizes) > 5, kind                                 # 매번 크기가 다르다


def test_nuisance_and_plan():
    geo = _geo()
    for kind in NUISANCES:
        assert nuisance_parts(kind, geo, random.Random(1))
    rng = random.Random(0)
    plans = [plan(rng, KINDS, 0.7) for _ in range(500)]
    bad = sum(1 for d, _ in plans if d)
    assert 300 < bad < 400
    assert any(len(d) == 2 for d, _ in plans) and any(n for _, n in plans)


def test_real_photo_nuisances():
    """실사 오검출 대응 무늬: 고무색은 한 바퀴 전체·결함 아래, 반사광은 휠 긁힘보다 넓다."""
    from tire_station.map_defects import RUBBER_LIFT, TONE_LIFT
    geo = _geo()
    (_, (pts, _, _), rgb), = nuisance_parts("rubber_tone", geo, random.Random(3))
    angles = sorted({round(math.degrees(math.atan2(y, x)), 1) % 360 for x, y, _ in pts})
    assert max(b - a for a, b in zip(angles, angles[1:] + [angles[0] + 360])) < 5   # 360° 전체, 빈틈 없음
    per = len(pts) // 97                                       # segs 96 -> 97줄, 줄마다 rings+1 점
    widths = [math.hypot(*pts[i + per - 1][:2]) - math.hypot(*pts[i][:2]) for i in range(0, len(pts), per)]
    assert max(widths) - min(widths) < 1e-6                    # 끝도 가늘어지지 않는다
    rs = [math.hypot(x, y) for x, y, _ in pts]
    assert min(rs) < geo.rubber[0] and max(rs) > geo.outer - 0.01   # 옆면 전체(숄더 끝까지)
    assert TONE_LIFT < RUBBER_LIFT and max(rgb) < 0.09 and max(rgb) - min(rgb) < 0.01   # 어두운 무채색만 정상
    full = [defect_parts("wrong_material", geo, random.Random(s)) for s in range(200)]
    def full_ring(pts):
        ang = sorted({round(math.degrees(math.atan2(y, x)), 1) % 360 for x, y, _ in pts})
        return max(q - p for p, q in zip(ang, ang[1:] + [ang[0] + 360])) < 5
    rings = [p for p in full if full_ring(p[0][1][0])]
    assert 10 < len(rings) < 60                                # 이질 재질의 약 15%는 한 바퀴 전체 변색
    for seed in range(10):
        (_, (gp, _, _), _), = nuisance_parts("wheel_glare", geo, random.Random(seed))
        rs = [math.hypot(x, y) for x, y, _ in gp]
        assert max(rs) - min(rs) > 0.007                       # 반폭 4 mm 이상
    assert len(nuisance_parts("brand_text", geo, random.Random(0))) >= 5
