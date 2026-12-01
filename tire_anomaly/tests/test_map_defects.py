import math
import random

from tire_anomaly.map_defects import NUISANCES, Geometry, Surface, defect_parts, nuisance_parts, plan

KINDS = ("scratch", "hole", "wrong_material", "wheel_scratch", "wheel_hole")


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
                if kind.startswith("wheel"):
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
