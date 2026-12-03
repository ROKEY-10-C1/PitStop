"""USD 장면 → Nav2 맵(png + yaml). Isaac Sim 없이 usd-core만으로 동작.

장면의 모든 형상(Mesh, Cube, Cylinder, Sphere)을 월드 좌표로 바꾼 뒤
높이 구간 [z_min, z_max] 안에 걸치는 부분만 위에서 내려다본 모양으로 칠한다.
(Isaac Occupancy Map과 같은 원리: 그 높이에 있는 것만 장애물)

venvs/app/bin/python services/amr/usd_to_map.py \
    isaac/scene/wheel_cell.usda services/amr/maps/cell --z-min 0.05 --z-max 2.0
"""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw
from pxr import Gf, Usd, UsdGeom

FREE, OCC = 254, 0


def implicit_mesh(prim, time):
    """Cube/Cylinder/Sphere를 로컬 좌표 삼각형 메시로 바꾼다."""
    if prim.IsA(UsdGeom.Cube):
        h = UsdGeom.Cube(prim).GetSizeAttr().Get(time) / 2
        p = np.array([[x, y, z] for x in (-h, h) for y in (-h, h) for z in (-h, h)])
        f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
             (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
        return p, np.array(f)
    if prim.IsA(UsdGeom.Cylinder):
        c = UsdGeom.Cylinder(prim)
        r, hh, axis = c.GetRadiusAttr().Get(time), c.GetHeightAttr().Get(time) / 2, c.GetAxisAttr().Get(time)
        n = 16
        ring = [(r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n)]
        pts = [(a, b, s) for s in (-hh, hh) for a, b in ring]
        p = np.array(pts)
        if axis == 'X':
            p = p[:, [2, 0, 1]]
        elif axis == 'Y':
            p = p[:, [0, 2, 1]]
        f = []
        for i in range(n):
            j = (i + 1) % n
            f += [(i, j, n + j), (i, n + j, n + i), (0, i, j), (n, n + j, n + i)]
        return p, np.array(f)
    if prim.IsA(UsdGeom.Sphere):
        r = UsdGeom.Sphere(prim).GetRadiusAttr().Get(time)
        p = np.array([(r, 0, 0), (-r, 0, 0), (0, r, 0), (0, -r, 0), (0, 0, r), (0, 0, -r)])
        f = [(0, 2, 4), (2, 1, 4), (1, 3, 4), (3, 0, 4), (2, 0, 5), (1, 2, 5), (3, 1, 5), (0, 3, 5)]
        return p, np.array(f)
    return None


def mesh_data(prim, time):
    if prim.IsA(UsdGeom.Mesh):
        m = UsdGeom.Mesh(prim)
        pts, counts, idx = m.GetPointsAttr().Get(time), m.GetFaceVertexCountsAttr().Get(time), \
            m.GetFaceVertexIndicesAttr().Get(time)
        if not pts or not counts:
            return None
        pts, idx = np.asarray(pts, dtype=float), np.asarray(idx)
        tris, k = [], 0
        for c in counts:  # 다각형 → 부채꼴 삼각형
            tris += [(idx[k], idx[k + i], idx[k + i + 1]) for i in range(1, c - 1)]
            k += c
        return pts, np.array(tris, dtype=int).reshape(-1, 3)
    return implicit_mesh(prim, time)


def clip_to_slab(tri, z0, z1):
    """삼각형을 z0 <= z <= z1 구간으로 자른 다각형(XY)."""
    poly = [tuple(v) for v in tri]
    for z, keep_above in ((z0, True), (z1, False)):
        out = []
        for i, a in enumerate(poly):
            b = poly[(i + 1) % len(poly)]
            ina = a[2] >= z if keep_above else a[2] <= z
            inb = b[2] >= z if keep_above else b[2] <= z
            if ina:
                out.append(a)
            if ina != inb:
                t = (z - a[2]) / (b[2] - a[2])
                out.append(tuple(a[j] + t * (b[j] - a[j]) for j in range(3)))
        poly = out
        if not poly:
            return []
    return [(p[0], p[1]) for p in poly]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('stage')
    ap.add_argument('out', help='출력 경로 (확장자 없이). out.png, out.yaml 생성')
    ap.add_argument('--roots', nargs='+', default=['/World/Factory'],
                    help='포함할 프림 (기본: 고정 설비만. 차량·로봇은 /World/Orders)')
    ap.add_argument('--exclude', nargs='*', default=[], help='경로에 이 문자열이 있으면 제외')
    ap.add_argument('--z-min', type=float, default=0.05, help='바닥 표시선 제외')
    ap.add_argument('--z-max', type=float, default=2.0, help='AMR+차체 높이까지')
    ap.add_argument('--res', type=float, default=0.05)
    ap.add_argument('--time', type=float, default=0.0, help='시간(초). Orders 포함 시 그 순간 위치')
    ap.add_argument('--pad', type=float, default=0.5)
    ap.add_argument('--format', choices=['pgm', 'png'], default='pgm', help='pgm = map_saver와 같은 표준 형식')
    a = ap.parse_args()

    stage = Usd.Stage.Open(a.stage)
    tc = Usd.TimeCode(a.time * stage.GetTimeCodesPerSecond())
    xf = UsdGeom.XformCache(tc)
    bbox = UsdGeom.BBoxCache(tc, ['default', 'render'])

    rng = Gf.Range3d()
    for r in a.roots:
        rng.UnionWith(bbox.ComputeWorldBound(stage.GetPrimAtPath(r)).ComputeAlignedRange())
    xmin, ymin = rng.GetMin()[0] - a.pad, rng.GetMin()[1] - a.pad
    W = math.ceil((rng.GetMax()[0] + a.pad - xmin) / a.res)
    H = math.ceil((rng.GetMax()[1] + a.pad - ymin) / a.res)
    ytop = ymin + H * a.res

    img = Image.new('L', (W, H), FREE)
    draw = ImageDraw.Draw(img)
    to_px = lambda x, y: ((x - xmin) / a.res, (ytop - y) / a.res)

    n_prims = n_tris = 0
    for root in a.roots:
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root), Usd.TraverseInstanceProxies()):
            if not prim.IsA(UsdGeom.Gprim) or any(e in str(prim.GetPath()) for e in a.exclude):
                continue
            img_able = UsdGeom.Imageable(prim)
            if img_able.ComputeVisibility(tc) == UsdGeom.Tokens.invisible or \
                    img_able.ComputePurpose() == UsdGeom.Tokens.guide:
                continue
            data = mesh_data(prim, tc)
            if data is None:
                continue
            pts, tris = data
            M = np.array(xf.GetLocalToWorldTransform(prim))  # 행벡터 규약
            w = np.c_[pts, np.ones(len(pts))] @ M
            w = w[:, :3]
            T = w[tris]  # (n,3,3)
            zlo, zhi = T[:, :, 2].min(1), T[:, :, 2].max(1)
            hit = (zhi >= a.z_min) & (zlo <= a.z_max)
            if not hit.any():
                continue
            n_prims += 1
            for t in T[hit]:
                poly = clip_to_slab(t, a.z_min, a.z_max)
                if len(poly) >= 2:
                    pp = [to_px(x, y) for x, y in poly]
                    draw.polygon(pp, fill=OCC, outline=OCC)  # outline: 수직 벽(선)도 칠함
                    n_tris += 1

    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    img_path = out.with_suffix('.' + a.format)
    img.save(img_path)
    # map_saver_cli가 쓰는 것과 같은 모양의 yaml
    out.with_suffix('.yaml').write_text(
        f"# {a.stage}  roots={a.roots}  z=[{a.z_min}, {a.z_max}]  t={a.time}s\n"
        f"image: {img_path.name}\n"
        f"mode: trinary\n"
        f"resolution: {a.res}\n"
        f"origin: [{xmin:.4f}, {ymin:.4f}, 0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n")
    occ = (np.asarray(img) == OCC).mean() * 100
    print(f'{W}x{H} px ({W * a.res:.1f} x {H * a.res:.1f} m), origin=({xmin:.2f}, {ymin:.2f}), '
          f'prims={n_prims}, tris={n_tris}, occupied={occ:.1f}%')


if __name__ == '__main__':
    main()
