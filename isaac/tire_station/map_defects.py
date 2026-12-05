"""맵 타이어 위에 덮어 찍을 결함·방해 무늬 메시를 무작위로 만든다(capture_map.py, 2026-12-01).

빌드에 구운 결함(isaac/scene_build/visuals.outlet_defect)은 종류마다 모양이 하나라 모델이 그 모양만 외운다. 여기서는 타이어마다
크기·길이·굵기·위치·진하기가 다른 결함을 만들고, 결함이 아닌데 헷갈리는 무늬(먼지·얼룩·각인·휠 얼룩)를 라벨 없이 섞는다.

좌표는 휠 로컬(축 = +z, 카메라가 보는 면 = +z)이다. 타이어 고무 윗면 높이는 타이어 메시 점에서 반지름별 최댓값으로 구한다.
"""
from __future__ import annotations

import math
import random

# 고무 위에 띄우는 높이(m). 겹침 깜빡임(z-fighting)을 피할 만큼만
RUBBER_LIFT = 0.0012
FLANGE_LIFT = 0.0006


class Surface:
    """반지름 r -> 타이어 윗면 z. 점들을 2 mm 반지름 칸으로 나눠 칸별 최댓값."""

    def __init__(self, points, bin_m=0.002):
        self.bin = bin_m
        top = {}
        for x, y, z in points:
            if z <= 0:
                continue
            k = int(math.hypot(x, y) / bin_m)
            if z > top.get(k, -1.0):
                top[k] = z
        self.top = top

    def __call__(self, r):
        k = int(r / self.bin)
        near = [self.top[j] for j in range(k - 3, k + 4) if j in self.top]
        return (max(near) if near else 0.0) + 0.0025


class Geometry:
    """타이어·휠 치수. inner = 림 비드 반지름, outer = 타이어 반지름, rim_width = 림 폭."""

    def __init__(self, inner, outer, rim_width, surface):
        self.inner, self.outer, self.rim_width, self.surface = inner, outer, rim_width, surface
        self.rubber = (inner + 0.022, outer - 0.030)          # 카메라에 보이는 고무 옆면
        self.flange = (inner - 0.020, inner + 0.007)          # 림 플랜지 윗면(wheel_geometry.barrel)
        self.flange_z = rim_width / 2 + 0.010 + FLANGE_LIFT


def _strip(height, a0, span, rc, half, lift, wobble=0.0, phase=0.0, segs=28, rings=2, taper=True):
    """호를 따라가는 띠. rc = 가운데 반지름, half = 반폭, wobble = 반지름 흔들림(m), taper = 끝을 가늘게."""
    pts, counts, idx = [], [], []
    for i in range(segs + 1):
        t = i / segs
        a = math.radians(a0 + span * t)
        r_mid = rc + wobble * math.sin(phase + 2.3 * math.pi * t)
        narrow = 0.35 + 0.65 * math.sin(math.pi * t) ** 0.5 if taper else 1.0   # 끝이 가늘어지는 긁힘
        for k in range(rings + 1):
            r = r_mid + (2 * k / rings - 1) * half * narrow
            pts.append((r * math.cos(a), r * math.sin(a), height(r) + lift))
    for i in range(segs):
        for k in range(rings):
            b = i * (rings + 1) + k
            counts.append(4)
            idx += [b, b + 1, b + rings + 2, b + rings + 1]
    return pts, counts, idx


def _blob(height, cx, cy, rx, ry, lift, rng, seg=18, rough=0.25):
    """불규칙한 원(구멍·먼지·얼룩)."""
    rot = rng.uniform(0, math.pi)
    pts = [(cx, cy, height(math.hypot(cx, cy)) + lift)]
    for i in range(seg):
        a = 2 * math.pi * i / seg
        s = 1 + rng.uniform(-rough, rough)
        x0, y0 = rx * s * math.cos(a), ry * s * math.sin(a)
        x = cx + x0 * math.cos(rot) - y0 * math.sin(rot)
        y = cy + x0 * math.sin(rot) + y0 * math.cos(rot)
        pts.append((x, y, height(math.hypot(x, y)) + lift))
    idx = [v for i in range(seg) for v in (0, 1 + i, 1 + (i + 1) % seg)]
    return pts, [3] * seg, idx


def _grey(rng, lo, hi, tint=0.004):
    g = rng.uniform(lo, hi)
    return (g, g + rng.uniform(0, tint), g + rng.uniform(0, 2 * tint))


def defect_parts(kind, geo: Geometry, rng: random.Random):
    """[(이름, (pts, counts, idx), rgb)] 한 결함. 같은 종류도 크기·위치·진하기가 매번 다르다."""
    rub = geo.surface
    flat = lambda r: geo.flange_z      # noqa: E731
    a0 = rng.uniform(0, 360)
    if kind == "scratch":
        rc = rng.uniform(*geo.rubber)
        length = rng.uniform(0.03, 0.16)
        span = math.degrees(length / rc)
        groove_half = rng.uniform(0.0005, 0.0016)
        scuff_half = groove_half + rng.uniform(0.0015, 0.006)
        wob, ph = rng.uniform(0, 0.004), rng.uniform(0, 6.3)
        parts = [("Scuff", _strip(rub, a0, span, rc, scuff_half, RUBBER_LIFT, wob, ph), _grey(rng, 0.035, 0.10))]
        if rng.random() < 0.8:          # 홈이 안 보이는 쓸림만 있는 긁힘도 있다
            parts.append(("Groove", _strip(rub, a0 + 0.4, span - 0.8, rc, groove_half, RUBBER_LIFT + 0.0005, wob, ph),
                          _grey(rng, 0.0, 0.012)))
        return parts
    if kind == "hole":
        rc = rng.uniform(*geo.rubber)
        a = math.radians(a0)
        rx = rng.uniform(0.006, 0.025)
        ry = rx * rng.uniform(0.6, 1.0)
        return [("Mark", _blob(rub, rc * math.cos(a), rc * math.sin(a), rx, ry, RUBBER_LIFT, rng, rough=0.15),
                 _grey(rng, 0.0, 0.01))]
    if kind == "wrong_material":
        lo, hi = geo.rubber
        width = rng.uniform(0.25, 1.0) * (hi - lo)
        rc = rng.uniform(lo + width / 2, hi - width / 2) if hi - lo > width else (lo + hi) / 2
        span = rng.uniform(15, 90)
        base = rng.choice([(0.46, 0.33, 0.19), (0.30, 0.30, 0.28), (0.35, 0.18, 0.12), (0.20, 0.22, 0.26)])
        s = rng.uniform(0.5, 1.2)
        rgb = tuple(min(1.0, c * s) for c in base)
        if rng.random() < 0.15:
            # 옆면 한 바퀴 전체가 변색(갈색으로 바램 등)된 것도 불량이다: 공장 출하 타이어는 바래 있을 수 없다(2026-12-01).
            lo, hi = geo.inner + 0.012, geo.outer - 0.003
            return [("Mark", _strip(rub, 0.0, 360.0, (lo + hi) / 2, (hi - lo) / 2, RUBBER_LIFT, segs=96, rings=12,
                                    taper=False), rgb)]
        return [("Mark", _strip(rub, a0, span, rc, width / 2, RUBBER_LIFT, segs=36, rings=3), rgb)]
    if kind == "wheel_scratch":
        rc = rng.uniform(*geo.flange)
        length = rng.uniform(0.03, 0.15)
        span = math.degrees(length / rc)
        half = rng.uniform(0.0008, 0.003)
        rgb = _grey(rng, 0.18, 0.40) if rng.random() < 0.6 else _grey(rng, 0.80, 0.95)   # 어두운 긁힘 / 밝은 생알루미늄
        return [("Mark", _strip(flat, a0, span, rc, half, 0.0, rng.uniform(0, 0.002), rng.uniform(0, 6.3)), rgb)]
    if kind == "wheel_hole":
        rc = rng.uniform(*geo.flange)
        a = math.radians(a0)
        rx = rng.uniform(0.003, 0.010)
        return [("Mark", _blob(flat, rc * math.cos(a), rc * math.sin(a), rx, rx * rng.uniform(0.6, 1.0), 0.0, rng),
                 _grey(rng, 0.02, 0.15))]
    if kind == "crack":
        return _crack_parts(rub, geo, rng, a0)
    if kind == "foreign_object":
        rc = rng.uniform(*geo.rubber)
        a = math.radians(a0)
        cx, cy = rc * math.cos(a), rc * math.sin(a)
        rx = rng.uniform(0.003, 0.009)
        # 박힌 이물질: 어두운 틈(바닥) 위에 금속색 머리가 작게 올라온다
        return [("Gap", _blob(rub, cx, cy, rx * 1.5, rx * 1.5 * rng.uniform(0.7, 1.0), RUBBER_LIFT, rng, rough=0.2),
                 _grey(rng, 0.0, 0.012)),
                ("Head", _blob(rub, cx, cy, rx, rx * rng.uniform(0.6, 1.0), RUBBER_LIFT + 0.0006, rng, rough=0.1),
                 _grey(rng, 0.30, 0.75, tint=0.01))]
    if kind == "wheel_corrosion":
        rc = rng.uniform(*geo.flange)
        a = math.radians(a0)
        base = rng.choice([(0.42, 0.20, 0.07), (0.30, 0.15, 0.06), (0.52, 0.27, 0.10)])     # 주황·적갈색 녹
        parts = []
        for k in range(rng.randint(1, 3)):          # 큰 얼룩 하나에 작은 얼룩이 몇 개 붙는다
            da = math.radians(rng.uniform(-6, 6)) if k else 0.0
            r = min(max(rc + (rng.uniform(-0.004, 0.004) if k else 0.0), geo.flange[0] + 0.004), geo.flange[1] - 0.002)
            rx = rng.uniform(0.004, 0.009) * (1.0 if k == 0 else 0.5)
            s = rng.uniform(0.7, 1.15)
            parts.append((f"Rust{k}", _blob(flat, r * math.cos(a + da), r * math.sin(a + da), rx,
                                            rx * rng.uniform(0.6, 1.0), 0.0, rng, rough=0.35),
                          tuple(min(1.0, c * s) for c in base)))
        return parts
    raise ValueError(kind)


def _ribbon(height, path, half, lift):
    """xy 경로를 따라가는 가는 띠(끝으로 갈수록 가늘어짐). path = [(x, y)], 반폭 half."""
    pts, counts, idx = [], [], []
    n = len(path)
    for i, (x, y) in enumerate(path):
        x0, y0 = path[max(i - 1, 0)]
        x1, y1 = path[min(i + 1, n - 1)]
        dx, dy = x1 - x0, y1 - y0
        d = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / d, dx / d
        w = half * (0.25 + 0.75 * max(math.sin(math.pi * i / max(n - 1, 1)), 0.0) ** 0.5)
        for sgn in (-1, 1):
            px, py = x + sgn * w * nx, y + sgn * w * ny
            pts.append((px, py, height(math.hypot(px, py)) + lift))
    for i in range(n - 1):
        b = 2 * i
        counts.append(4)
        idx += [b, b + 1, b + 3, b + 2]
    return pts, counts, idx


def _crack_parts(rub, geo, rng, a0):
    """타이어 옆면 균열: 반지름 방향으로 꺾이며 뻗는 가는 줄 + 갈라지는 가지 0~2개. 긁힘보다 가늘고 곧지 않다."""
    lo, hi = geo.rubber

    def walk(r0, ang0, length, heading, step=0.004, jitter=0.22):
        x, y = r0 * math.cos(ang0), r0 * math.sin(ang0)
        path, h = [(x, y)], heading
        for _ in range(max(int(length / step), 3)):
            h += rng.uniform(-jitter, jitter)
            x += step * math.cos(h)
            y += step * math.sin(h)
            if not (lo - 0.005 < math.hypot(x, y) < hi + 0.005):
                break
            path.append((x, y))
        return path

    ang = math.radians(a0)
    r0 = rng.uniform(lo + 0.01, hi - 0.01)
    radial = ang + rng.choice([0.0, math.pi]) + rng.uniform(-0.8, 0.8)           # 대체로 반지름 쪽으로
    main = walk(r0, ang, rng.uniform(0.06, 0.15), radial)
    if len(main) < 3:                           # 바깥 경계에 바로 닿아 끊기면 짧은 직선으로 대체
        x0, y0 = r0 * math.cos(ang), r0 * math.sin(ang)
        main = [(x0, y0), (x0 + 0.006, y0 + 0.001), (x0 + 0.012, y0 + 0.003)]
    half = rng.uniform(0.0006, 0.0014)
    col = _grey(rng, 0.0, 0.012)
    edge = _grey(rng, 0.06, 0.14)             # 검은 고무 위에서 보이도록 갈라진 틈 가장자리가 살짝 밝게 쓸린다
    parts = [("Edge0", _ribbon(rub, main, half * 3.2, RUBBER_LIFT), edge),
             ("Crack0", _ribbon(rub, main, half, RUBBER_LIFT + 0.0005), col)]
    for k in range(rng.choice([0, 1, 1, 2])):
        i = rng.randint(1, max(len(main) - 2, 1))
        bx, by = main[i]
        br = walk(math.hypot(bx, by), math.atan2(by, bx), rng.uniform(0.015, 0.05),
                  radial + rng.choice([-1, 1]) * rng.uniform(0.5, 1.1), jitter=0.3)
        if len(br) >= 3:
            parts.append((f"Edge{k + 1}", _ribbon(rub, br, half * 2.2, RUBBER_LIFT), edge))
            parts.append((f"Crack{k + 1}", _ribbon(rub, br, half * 0.7, RUBBER_LIFT + 0.0005), col))
    return parts


NUISANCES = ("dust", "stain", "mold_text", "wheel_smudge", "rubber_tone", "brand_text", "wheel_glare")
# 실사 바퀴 사진 시험(2026-12-01)에서 오검출을 낸 것: 고무 밝기 차이(이질 재질로), 큰 상표 글자, 휠 반사광(휠 긁힘으로).
# 이것들을 라벨 없는 정상 무늬로 넣는다. 갈색으로 바랜 고무는 공장 출하품에 없으므로 정상이 아니라 이질 재질 결함이다.
TONE_LIFT = RUBBER_LIFT * 0.5          # 고무색 링은 결함 무늬보다 아래에 깐다(결함이 그 위에 보이게)


def nuisance_parts(kind, geo: Geometry, rng: random.Random):
    """결함이 아닌 무늬(라벨 없음): 먼지(밝은 흐린 덩어리), 얼룩(물 자국 고리), 각인(작은 글자 줄), 휠 얼룩,
    고무 밝기(옆면 한 바퀴 전체가 조금 밝은 회색: 조명·이형제), 상표 글자(크고 밝은 글자 줄), 휠 반사광(넓고 흐린 밝은 띠)."""
    rub = geo.surface
    flat = lambda r: geo.flange_z      # noqa: E731
    a0 = rng.uniform(0, 360)
    if kind == "rubber_tone":
        # 새 타이어의 밝기 차이(조명 반사·이형제)만 정상으로 본다. 색이 도는(갈색 등) 고무는 이질 재질 결함이다.
        # 옆면 전체(림 플랜지 바로 바깥 ~ 숄더 끝)를 덮는다. geo.rubber(결함 위치 범위)만 덮으면 바깥 30 mm가
        # 검게 남아 두 색 링처럼 보였다(2026-12-01). 숄더 곡면을 따라가도록 반지름 방향을 잘게 나눈다.
        lo, hi = geo.inner + 0.012, geo.outer - 0.003
        rgb = _grey(rng, 0.03, 0.08)                        # 무채색 회색, 이질 재질 색(0.10 이상·유채색)보다 어둡다
        return [("Tone", _strip(rub, 0.0, 360.0, (lo + hi) / 2, (hi - lo) / 2, TONE_LIFT, segs=96, rings=12,
                                 taper=False),
                 rgb)]
    if kind == "brand_text":
        rc = rng.uniform(*geo.rubber)
        rgb = _grey(rng, 0.05, 0.35)                        # 각인보다 크고 밝다(흰 글자 타이어 포함)
        height = rng.uniform(0.006, 0.016)
        n = rng.randint(5, 14)
        step = math.degrees(height * rng.uniform(0.7, 1.1) / rc)
        parts = []
        for j in range(n):
            parts.append((f"Char_{j}", _strip(rub, a0 + j * step, step * rng.uniform(0.45, 0.75), rc, height / 2,
                                              RUBBER_LIFT, segs=2, rings=1), rgb))
        return parts
    if kind == "wheel_glare":
        rc = rng.uniform(*geo.flange)
        span = rng.uniform(20, 70)
        half = rng.uniform(0.004, 0.009)                    # 휠 긁힘(0.8~3 mm 반폭)보다 넓고 길다
        return [("Glare", _strip(flat, a0, span, rc, half, 0.0, segs=24), _grey(rng, 0.85, 1.0))]
    if kind == "dust":
        rc, a = rng.uniform(*geo.rubber), math.radians(a0)
        r = rng.uniform(0.008, 0.035)
        return [("Dust", _blob(rub, rc * math.cos(a), rc * math.sin(a), r, r * rng.uniform(0.4, 1), RUBBER_LIFT, rng,
                               rough=0.45), _grey(rng, 0.035, 0.09))]
    if kind == "stain":
        rc, a = rng.uniform(*geo.rubber), math.radians(a0)
        r = rng.uniform(0.012, 0.03)
        cx, cy = rc * math.cos(a), rc * math.sin(a)
        return [("Stain", _blob(rub, cx, cy, r, r * rng.uniform(0.6, 1), RUBBER_LIFT, rng, rough=0.2),
                 _grey(rng, 0.022, 0.04))]
    if kind == "mold_text":
        rc = rng.uniform(*geo.rubber)
        rgb = _grey(rng, 0.025, 0.05)
        parts = []
        n = rng.randint(4, 10)
        step = math.degrees(rng.uniform(0.008, 0.014) / rc)
        for j in range(n):
            parts.append((f"Char_{j}", _strip(rub, a0 + j * step, step * 0.6, rc, rng.uniform(0.003, 0.006),
                                              RUBBER_LIFT, segs=2, rings=1), rgb))
        return parts
    if kind == "wheel_smudge":
        rc, a = rng.uniform(*geo.flange), math.radians(a0)
        r = rng.uniform(0.006, 0.02)
        return [("Smudge", _blob(flat, rc * math.cos(a), rc * math.sin(a), r, r * rng.uniform(0.5, 1), 0.0, rng,
                                 rough=0.4), _grey(rng, 0.45, 0.56))]
    raise ValueError(kind)


def plan(rng: random.Random, kinds, defect_ratio=0.7, second=0.15, nuisance_max=3):
    """한 타이어에 붙일 (결함 종류 목록, 방해 무늬 목록)."""
    defects = []
    if rng.random() < defect_ratio:
        defects.append(rng.choice(kinds))
        if rng.random() < second:
            defects.append(rng.choice(kinds))
    nuis = [rng.choice(NUISANCES) for _ in range(rng.randint(0, nuisance_max))]
    return defects, nuis
