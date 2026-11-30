"""그리퍼 레이저 프로파일러(2D 선 레이저 2개) — 실제 빔 거리 측정 (2026-11-30, 반복 벤치 C 단계).

정답 자세에 잡음을 더하던 laser_measure 대신, 빔마다 PhysX 레이캐스트로 거리를 재고 그 점들로 그리퍼 안 휠 자세를 계산한다.
센서는 정답을 모른다: 측정 범위(STANDOFF ± RANGE) 안에서 처음 맞은 면의 거리만 받는다(그 밖이면 응답 없음).

배치(그리퍼 프레임 G, 원점 ≈ 잡은 휠 중심, z_G = 휠 축 바깥): 그리퍼 몸체 아래에 프로파일러 두 대, 빔은 −z_G(휠 바깥면 쪽).
선 A는 x_G, 선 B는 y_G 방향으로 휠 중심을 가로지른다. 맞는 면은 휠 결합면 패드 앞면(휠 로컬 z +60 mm)이고 중심 보어(Ø67.1)와
체결 구멍에서는 빔이 빠진다.

계산: (1) 두 선의 패드 점으로 평면 → 축 방향 위치·기울기 2축. (2) 각 선이 중심 보어를 가로지르며 끊기는 두 경계의 중점 = 휠 중심의
그 방향 좌표(현의 중점). (3) 휠 축 둘레 회전각은 집을 때 손목 카메라로 잰 값(그리퍼 기준)을 이어 쓴다.
센서 값(가정, 실제 기종이 정해지면 바꾼다): 선 길이 160 mm, 점 간격 PITCH, 높이 잡음 Z_SIGMA(산업용 2D 프로파일러 수준).
"""
import math
import os

import numpy as np

STANDOFF = .080                     # 센서 기준 거리(패드 앞면까지, m)
RANGE = .025                        # 측정 범위 ±
HALF_LEN = .080                     # 선 반길이
PITCH = float(os.environ.get("MOUNT_PROFILE_PITCH_MM", ".05")) / 1000
Z_SIGMA = float(os.environ.get("MOUNT_PROFILE_Z_SIGMA_MM", ".002")) / 1000
PAD_FRONT_Z = .060                  # 휠 로컬: 결합면 패드 앞면(원점에서)
BORE_R = .0671 / 2


def _rot_to(n):
    """z축을 n으로 돌리는 최소 회전."""
    z = np.array([0., 0., 1.])
    v = np.cross(z, n)
    s, c = np.linalg.norm(v), float(z @ n)
    if s < 1e-12:
        return np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]]) / s
    a = math.atan2(s, c)
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


class LaserProfiler:
    def __init__(self, stage, label, rng):
        from pxr import Gf, UsdGeom
        self.stage, self.label, self.rng = stage, label, rng
        self.z0 = PAD_FRONT_Z + STANDOFF                       # 센서 면 높이(G)
        self.s = np.arange(-HALF_LEN, HALF_LEN + 1e-9, PITCH)
        self.lines = (np.array([1., 0., 0.]), np.array([0., 1., 0.]))
        # 보이기: 프로파일러 두 대(몸체)와 빔 선(측정할 때만 빨갛게)
        self.ops = []
        root = f"/World/MountCams/Laser{label}"
        for k, u in enumerate(self.lines):
            box = UsdGeom.Cube.Define(stage, f"{root}_Head{k}")
            box.CreateSizeAttr(1.)
            box.CreateDisplayColorAttr([Gf.Vec3f(.85, .85, .2)])
            beam = UsdGeom.Cube.Define(stage, f"{root}_Beam{k}")
            beam.CreateSizeAttr(1.)
            beam.CreateDisplayColorAttr([Gf.Vec3f(1., .05, .05)])
            beam.CreateVisibilityAttr("invisible")
            ops = []
            for prim in (box, beam):
                xf = UsdGeom.Xformable(prim)
                xf.ClearXformOpOrder()
                ops.append(xf.AddTransformOp())
            self.ops.append((ops, beam, u))

    def follow(self, RG, oG, beam_on=False):
        """보이기: 프로파일러 몸체(선 방향으로 긴 상자)를 그리퍼에 두고, 측정 중이면 빔 면을 그린다."""
        from pxr import Gf
        for k, (ops, beam, u) in enumerate(self.ops):
            v = np.cross([0., 0., 1.], u)
            R = RG @ np.column_stack((u, v, [0., 0., 1.]))
            for op, (size, centre) in zip(ops, (((.09, .035, .03), (0., 0., self.z0 + .015 + .01 * k)),
                                                ((2 * HALF_LEN, .0006, STANDOFF), (0., 0., self.z0 - STANDOFF / 2)))):
                m = Gf.Matrix4d(1.).SetScale(Gf.Vec3d(*size))
                r = Gf.Matrix4d(1.)
                r.SetRotateOnly(Gf.Matrix3d(*R.T.ravel()))
                m = m * r
                m.SetTranslateOnly(Gf.Vec3d(*(np.asarray(oG) + RG @ np.asarray(centre))))
                op.Set(m)
            beam.GetVisibilityAttr().Set("inherited" if beam_on else "invisible")

    def scan(self, RG, oG):
        """두 선의 레이캐스트. 반환 [(s, 맞음 여부, G 좌표 점)]."""
        from omni.physx import get_physx_scene_query_interface
        sq = get_physx_scene_query_interface()
        d_world = tuple(float(v) for v in RG @ np.array([0., 0., -1.]))
        out = []
        for u in self.lines:
            hit = np.zeros(len(self.s), bool)
            pts = np.full((len(self.s), 3), np.nan)
            for i, s in enumerate(self.s):
                o_g = u * s + np.array([0., 0., self.z0])
                o_w = np.asarray(oG) + RG @ o_g
                r = sq.raycast_closest(tuple(float(v) for v in o_w), d_world, STANDOFF + RANGE)
                if r.get("hit"):
                    dist = float(r["distance"])
                    if dist >= STANDOFF - RANGE:                       # 측정 범위 안만(그 밖은 응답 없음)
                        dist += self.rng.normal(0., Z_SIGMA)
                        hit[i] = True
                        pts[i] = o_g + np.array([0., 0., -dist])
            out.append((u, hit, pts))
        return out

    def measure(self, RG, oG, spin_G):
        """그리퍼 안 휠 자세 (R_GW, p_GW)와 진단값. 실패면 (None, None, 진단)."""
        data = self.scan(RG, oG)
        pad = np.concatenate([p[h] for _, h, p in data])
        diag = dict(points=int(len(pad)))
        if len(pad) < 50:
            diag["reason"] = "패드 점 부족"
            return None, None, diag
        c = pad.mean(axis=0)
        n = np.linalg.svd(pad - c, full_matrices=False)[2][-1]
        if n[2] < 0:
            n = -n
        res = (pad - c) @ n
        keep = np.abs(res) < max(5 * np.std(res), 3 * Z_SIGMA + 1e-5)    # 구멍 가장자리 튐 제거 후 다시 맞춤
        c = pad[keep].mean(axis=0)
        n = np.linalg.svd(pad[keep] - c, full_matrices=False)[2][-1]
        n = n if n[2] > 0 else -n
        diag["plane_rmse_um"] = round(float(np.sqrt(np.mean(((pad[keep] - c) @ n) ** 2))) * 1e6, 2)
        centre = []
        for u, hit, _ in data:
            # 가운데를 지나는 가장 긴 '응답 없음' 구간 = 중심 보어. 경계는 맞음/없음 사이 중간
            best = None
            i = 0
            while i < len(hit):
                if hit[i]:
                    i += 1
                    continue
                j = i
                while j < len(hit) and not hit[j]:
                    j += 1
                if 0 < i and j < len(hit):
                    lo, hi = (self.s[i - 1] + self.s[i]) / 2, (self.s[j - 1] + self.s[j]) / 2
                    if lo < 0 < hi and (best is None or hi - lo > best[1] - best[0]):
                        best = (lo, hi)
                i = j
            if best is None or not (1.2 * BORE_R < best[1] - best[0] < 2.2 * BORE_R):
                diag["reason"] = "중심 보어 경계 못 찾음"
                return None, None, diag
            centre.append((best[0] + best[1]) / 2)
            diag.setdefault("bore_chord_mm", []).append(round((best[1] - best[0]) * 1000, 3))
        # 중심의 평면 위 점: 선 A가 x, 선 B가 y 좌표를 준다(현의 중점). 높이는 평면에서
        x, y = centre
        z = c[2] - (n[0] * (x - c[0]) + n[1] * (y - c[1])) / n[2]
        front = np.array([x, y, z])
        R_GW = _rot_to(n) @ np.array([[math.cos(spin_G), -math.sin(spin_G), 0.],
                                      [math.sin(spin_G), math.cos(spin_G), 0.], [0., 0., 1.]])
        p_GW = front - R_GW[:, 2] * PAD_FRONT_Z                 # 휠 원점 = 패드 앞면 중심에서 60 mm 안쪽
        return R_GW, p_GW, diag
