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

import numpy as np


POSE_SKIP_TOL = 2e-5   # 표시용 센서 자세: 마지막으로 쓴 값과 이 안이면(20 µm, 회전행렬 성분 0.001° 정도) USD에 다시 쓰지 않는다


def same_pose(last, RG, oG, tol=POSE_SKIP_TOL):
    """마지막으로 USD에 쓴 (RG, oG)와 tol 이내면 True. 쉬는 로봇의 PhysX 관절도 매 스텝 1e-9쯤 떨리므로 정확히 같을 때만
    건너뛰면 한 번도 안 맞는다(2026-12-04 프로파일). 쓴 값과 비교하므로 오차가 쌓이지 않는다. 표시용에만 쓴다(촬영·측정 자세는 따로 갱신)."""
    return (last is not None and float(np.abs(last[0] - RG).max()) < tol and float(np.abs(last[1] - oG).max()) < tol)

# 센서는 그리퍼 몸체 아래면(z_G 0.153)에 붙여 패드 앞면까지 92 mm. 측정 범위 ±35 mm(57–127 mm): 패드(92)와 허브 앞 32 mm에서
# 보어 너머 파일럿 끝(92 + 14 + 20 = 126)이 한 스캔에 들어온다(상대 측정, 2026-11-30). 실제 기종은 이 범위로 고른다
# 2026-11-30 실제 제품형 외형(높이 35 mm 하우징)이 그리퍼 몸체 아래로 나오게 창을 35 mm 내림: 패드까지 57 mm, 범위 22–92 mm
STANDOFF = .057                     # 센서 기준 거리(패드 앞면까지, m)
RANGE = .040                        # 측정 범위 ± (2026-12-01: 35→40 mm, 첫 패스 틈 32.8 mm에서도 파일럿 끝 평면이 범위 안)
# 2026-12-01: 두 선 모두 휠 중심을 지난다(상대 측정). ±20 mm 비켜 간 선은 다각형 충돌 형상(convexHull 꼭짓점 64개 제한)에서
# 현 중점이 0.12–0.19 mm 치우쳤다(허브 축 탐침, D_probe). 하우징이 겹치지 않게 각 센서를
# 자기 선 방향으로 SHIFT만큼 민다(선 A 하우징 x 7–43 mm, 선 B 하우징 x −77–0 mm, 같은 높이). 선 길이 160 mm라 보어 반대쪽
# 패드도 21 mm 남는다. 몸체(휠 중심 아래 141 mm)에서 세운 브래킷 판에 단다(보이기용, add_bracket)
SHIFT = .025
PAD_T = .014                        # 결합면 패드 두께
PILOT_LEN = .012                    # 허브 파일럿 길이(허브 면에서)
HALF_LEN = .080                     # 선 반길이
PITCH = .05 / 1000                  # 선 위 측정점 간격
Z_SIGMA = .002 / 1000               # 높이 측정 잡음(1σ)
PAD_FRONT_Z = .060                  # 휠 로컬: 결합면 패드 앞면(원점에서)
BORE_R = .0671 / 2
PILOT_END_R = .06694 / 2 - .001    # 도면: 허브 파일럿 끝면 반경(Ø66.94 − 끝 모따기 1 mm, isaac/cell_runtime/mount/cell_mount._hub)


def _pad_depth(hit, dist):
    """패드 앞면 거리: 기준 거리(STANDOFF) ±5 mm 안의 점의 중앙값. 휠은 그리퍼에 물려 패드가 늘 기준 거리 근처다.
    2026-12-01: 전체 점의 중앙값은 선을 한쪽으로 민 뒤(SHIFT) 패드 밖 면·파일럿 점이 많아져 패드를 못 잡았다."""
    near = hit & (np.abs(dist - STANDOFF) < .005)
    return float(np.median(dist[near])) if near.any() else np.nan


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
    """그리퍼에 단 2D 선 레이저 두 대(서로 직교, 휠 중심을 지남, 선 160 mm·점 간격 PITCH) 모델. PhysX 레이캐스트로 장면의
    실제 표면을 찍고 높이 잡음을 더한다(정답 자세는 쓰지 않음). measure = 그리퍼 안 휠, measure_relative = 휠–허브 상대."""
    def __init__(self, stage, label, rng):
        from pxr import Gf, UsdGeom
        self.stage, self.label, self.rng = stage, label, rng
        self.z0 = PAD_FRONT_Z + STANDOFF                       # 센서 면 높이(G)
        self.s = np.arange(-HALF_LEN, HALF_LEN + 1e-9, PITCH)
        self.lines = (np.array([1., 0., 0.]), np.array([0., 1., 0.]))
        # 두 센서가 가운데서 겹치지 않게 선을 비켜 둔다(선 A: y +20 mm, 선 B: x −20 mm). 현의 중점은 그래도 그 방향 중심 좌표
        self.offsets = (np.array([SHIFT, 0., 0.]), np.array([0., SHIFT, 0.]))   # 자기 선 방향으로만 이동(선은 중심을 지남)
        # 보이기(물리 없음): 2D 레이저 프로파일러(Keyence LJ-X·LMI Gocator 계열 모양을 본뜸). 로컬: x = 레이저 선 방향,
        # y = 삼각측량 기준선(발광 창 → 수광 창), z = 위. 아래면(z 0)이 창 면. 측정 중에만 빨간 부채꼴과 면 위 선
        self.roots = []
        root = f"/World/MountCams/Laser{label}"

        def box(path, centre, size, colour):
            c = UsdGeom.Cube.Define(stage, path)
            c.CreateSizeAttr(1.)
            c.AddTranslateOp().Set(Gf.Vec3d(*centre))
            c.AddScaleOp().Set(Gf.Vec3f(*size))
            c.CreateDisplayColorAttr([Gf.Vec3f(*colour)])
            return c
        for k, u in enumerate(self.lines):
            base = f"{root}_{k}"
            xf = UsdGeom.Xform.Define(stage, base)
            xf.ClearXformOpOrder()
            op = xf.AddTransformOp()
            box(base + "/Housing", (0., .0375, .0175), (.036, .075, .035), (.55, .57, .60))       # 알루미늄 하우징
            box(base + "/Cap", (0., .0375, .0365), (.038, .077, .003), (.10, .25, .45))           # 위 덮개(제품 색 띠)
            box(base + "/Emitter", (0., .005, -.0005), (.020, .005, .001), (.85, .05, .05))      # 발광 창(선 바로 위)
            box(base + "/Receiver", (0., .050, -.0005), (.026, .022, .001), (.05, .05, .07))     # 수광 창(렌즈)
            box(base + "/Cable", (0., .081, .020), (.010, .012, .010), (.08, .08, .08))
            fan = UsdGeom.Mesh.Define(stage, base + "/Fan")       # 발광 창에서 휠 면(−STANDOFF)의 선까지 부채꼴
            reach = STANDOFF
            fan.CreatePointsAttr([Gf.Vec3f(0., .005, -.001), Gf.Vec3f(-HALF_LEN, 0., -reach),
                                  Gf.Vec3f(HALF_LEN, 0., -reach)])
            fan.CreateFaceVertexCountsAttr([3])
            fan.CreateFaceVertexIndicesAttr([0, 1, 2])
            fan.CreateDoubleSidedAttr(True)
            fan.CreateDisplayColorAttr([Gf.Vec3f(1., .1, .05)])
            fan.CreateDisplayOpacityAttr([.35])
            line = box(base + "/Line", (0., 0., -reach + .0004), (2 * HALF_LEN, .0012, .0006), (1., 0., 0.))
            for prim in (fan, line):
                prim.CreateVisibilityAttr("invisible")
            self.roots.append((op, (fan, line), u, self.offsets[k]))
        # 브래킷(보이기용, 2026-12-01): 그리퍼 몸체는 y_G −0.137~+0.027, 앞면 z_G 0.153(scene.CHORD_Y = −R cos 80° = −0.055).
        # 레이저 하우징 윗면(z_G 0.155)은 몸체 앞면에 붙고, 몸체 위로 나온 부분(y > 0.027)과 D405는 몸체 윗면에서 위로 뻗은
        # 센서판(20 mm, 아래쪽은 몸체 안에 묻혀 볼트로 고정된 모양)에 단다(스페이서 6.5 mm). 휠·허브와 닿지 않는다. 충돌 형상 없음
        bxf = UsdGeom.Xform.Define(stage, f"{root}_Bracket")
        bxf.ClearXformOpOrder()
        self.bracket_op = bxf.AddTransformOp()
        alu = (.62, .64, .66)
        box(f"{root}_Bracket/Plate", (.0175, .0375, .1715), (.205, .095, .020), alu)
        for k, (u, off) in enumerate(zip(self.lines, self.offsets)):
            v = np.cross([0., 0., 1.], u)
            c = off + v * .0375
            box(f"{root}_Bracket/Spacer{k}", (float(c[0]), float(c[1]), .15825), (.030, .030, .0065), alu)
        self.beam_on = False
        self._last = None                  # 마지막으로 쓴 그리퍼 자세(같으면 USD에 다시 쓰지 않는다)
        self._vis = None                   # 마지막으로 쓴 가시성(beam_on). None이면 아직 안 씀 → 처음 한 번은 쓴다

    def follow(self, RG, oG, beam_on=None):
        """보이기: 프로파일러를 그리퍼에 두고, beam_on이면(측정 중) 부채꼴 빔을 켠다. None이면 이전 상태 유지."""
        from pxr import Gf
        if beam_on is not None:
            self.beam_on = beam_on
        if self._vis != self.beam_on:                        # 가시성은 바뀔 때만 쓴다(매 스텝 쓰면 USD 변경 알림이 쌓인다)
            self._vis = self.beam_on
            for _, shapes, _, _ in self.roots:
                for prim in shapes:
                    prim.GetVisibilityAttr().Set("inherited" if self.beam_on else "invisible")
        RG, oG = np.asarray(RG, float), np.asarray(oG, float)
        if same_pose(self._last, RG, oG):
            return                                           # 자세가 같으면 USD 쓰기를 건너뛴다(2026-12-04 성능)
        self._last = (RG.copy(), oG.copy())
        mb = Gf.Matrix4d(1.)
        mb.SetRotateOnly(Gf.Matrix3d(*RG.T.ravel()))
        mb.SetTranslateOnly(Gf.Vec3d(*oG))
        self.bracket_op.Set(mb)
        for k, (op, shapes, u, off) in enumerate(self.roots):
            v = np.cross([0., 0., 1.], u)                    # 선 A 하우징은 +y, 선 B는 −x 쪽으로 뻗는다(겹치지 않게)
            R = RG @ np.column_stack((u, v, [0., 0., 1.]))
            m = Gf.Matrix4d(1.)
            m.SetRotateOnly(Gf.Matrix3d(*R.T.ravel()))
            m.SetTranslateOnly(Gf.Vec3d(*(oG + RG @ (off + np.array([0., 0., self.z0])))))
            op.Set(m)

    def scan(self, RG, oG):
        """두 선의 레이캐스트. 반환 [(s, 맞음 여부, G 좌표 점)]."""
        from omni.physx import get_physx_scene_query_interface
        sq = get_physx_scene_query_interface()
        d_world = tuple(float(v) for v in RG @ np.array([0., 0., -1.]))
        out = []
        self.last_paths = []                                   # 확인 시험용: 점마다 맞은 충돌 형상 경로
        for u, off in zip(self.lines, self.offsets):
            paths = [None]*len(self.s)
            self.last_paths.append(paths)
            hit = np.zeros(len(self.s), bool)
            pts = np.full((len(self.s), 3), np.nan)
            dist_all = np.full(len(self.s), np.nan)
            for i, s in enumerate(self.s):
                o_g = u * s + off + np.array([0., 0., self.z0])
                o_w = np.asarray(oG) + RG @ o_g
                r = sq.raycast_closest(tuple(float(v) for v in o_w), d_world, STANDOFF + RANGE)
                if r.get("hit"):
                    paths[i] = r.get("collision")
                    dist = float(r["distance"])
                    if dist >= STANDOFF - RANGE:              # 측정 범위 안만(그 밖은 응답 없음)
                        dist += self.rng.normal(0., Z_SIGMA)
                        hit[i] = True
                        dist_all[i] = dist
                        pts[i] = o_g + np.array([0., 0., -dist])
            out.append((u, hit, pts, dist_all))
        self.last = [(self.s + off @ u, d.copy()) for (u, _, _, d), off in zip(out, self.offsets)]  # 그림용(G 좌표)
        return out

    @staticmethod
    def _gap_run(s, solid):
        """s = 0을 지나는 가장 긴 '패드 없음' 구간의 경계(맞음/없음 사이 중간). 없으면 None."""
        best, i = None, 0
        while i < len(solid):
            if solid[i]:
                i += 1
                continue
            j = i
            while j < len(solid) and not solid[j]:
                j += 1
            if 0 < i and j < len(solid):
                lo, hi = (s[i - 1] + s[i]) / 2, (s[j - 1] + s[j]) / 2
                if lo < 0 < hi and (best is None or hi - lo > best[1] - best[0]):
                    best = (lo, hi)
            i = j
        return best

    @staticmethod
    def _solid_run(s, solid, lo, hi):
        """(lo, hi) 안에서 가장 긴 '맞음' 구간의 경계."""
        best, i = None, 0
        idx = np.where((s > lo) & (s < hi))[0]
        if not len(idx):
            return None
        a, b = idx[0], idx[-1] + 1
        i = a
        while i < b:
            if not solid[i]:
                i += 1
                continue
            j = i
            while j < b and solid[j]:
                j += 1
            if i > a and j < b:
                r = ((s[i - 1] + s[i]) / 2, (s[j - 1] + s[j]) / 2)
                if best is None or r[1] - r[0] > best[1] - best[0]:
                    best = r
            i = j
        return best

    @staticmethod
    def _edge_run(s, solid, lo, hi):
        """(lo, hi) 안의 가장 긴 '맞음' 구간이 한쪽 끝(보어 가장자리)에 붙어 있으면 (안쪽 경계 lo, hi, 붙은 쪽 −1/+1)."""
        idx = np.where((s > lo) & (s < hi))[0]
        if len(idx) < 3:
            return None
        best, i = None, 0
        sol = solid[idx]
        while i < len(idx):
            if not sol[i]:
                i += 1
                continue
            j = i
            while j < len(idx) and sol[j]:
                j += 1
            if best is None or j - i > best[1] - best[0]:
                best = (i, j)
            i = j
        if best is None:
            return None
        i, j = best
        at_lo, at_hi = i == 0, j == len(idx)
        if at_lo == at_hi or s[idx[j - 1]] - s[idx[i]] < BORE_R:
            return None
        a = s[idx[i]] if at_lo else (s[idx[i - 1]] + s[idx[i]]) / 2
        b = s[idx[j - 1]] if at_hi else (s[idx[j - 1]] + s[idx[j]]) / 2
        return a, b, (-1 if at_lo else 1)

    def measure_relative(self, RG, oG):
        """허브 앞(스터드 직전)에서: 빔이 보어를 지나 허브 파일럿 끝을 본다. 선마다 보어 현 중점(휠)과 파일럿 끝면 현 중점(허브)의
        차이 = 그 방향의 휠–허브 상대 어긋남. 반환 (e_G (2,) 허브 − 휠, 진단). 실패면 (None, 진단)."""
        data = self.scan(RG, oG)
        e, diag = [], {}
        for k, (u, hit, _, dist) in enumerate(data):
            sk = self.s + self.offsets[k] @ u                   # 선 위 위치(G 좌표, 하우징 이동 반영)
            d_pad = _pad_depth(hit, dist)
            pad = hit & (np.abs(dist - d_pad) < .003)
            bore = self._gap_run(sk, pad)
            if bore is None:
                diag["reason"] = "보어 경계 못 찾음"
                return None, diag
            deep = hit & (dist > d_pad + PAD_T + .002)               # 패드보다 깊은 면 = 보어 너머 파일럿 끝
            inside = deep & (sk > bore[0]) & (sk < bore[1])
            if not inside.any():
                diag["reason"] = "파일럿 끝 못 찾음"
                return None, diag
            # 2026-12-01: 범위 끝(모따기 경사면에서 잘림) 대신 파일럿 끝 평면의 경계로 판정. 빔이 허브 축에서 기울면(그리퍼가
            # 휠 기울기만큼 기울어 2 mrad대) 끝면 깊이가 선을 따라 변해(65 mm에서 0.14 mm) 같은 깊이 ±0.1 mm로는 한쪽이
            # 잘렸다 → 깊이 = c + k·s 직선에 맞추고 그 직선에서 ±0.1 mm. k(선 방향 기울기) = 허브 축의 그 방향 성분
            d_tip = np.median(dist[inside])
            near = inside & (np.abs(dist - d_tip) < .0003)
            k_s, c_s = 0., d_tip
            for _ in range(3):
                if near.sum() < 20:
                    break
                k_s, c_s = np.polyfit(sk[near], dist[near], 1)
                near = deep & (np.abs(dist - (c_s + k_s * sk)) < .0001)
            pilot_hit = near
            pil = self._solid_run(sk, pilot_hit, *bore)
            m_b = (bore[0] + bore[1]) / 2
            if pil is None or pil[1] - pil[0] < BORE_R:
                # 한쪽 경계만 보임(2026-12-01): 휠–허브가 1 mm 넘게 어긋나면 파일럿 끝면 한쪽이 보어 가장자리(패드) 뒤로 숨는다.
                # 보이는 쪽 경계 + 도면의 파일럿 끝면 반경으로 중심을 어림한다(한 번 옮긴 뒤 다음 측정은 양쪽 경계로 정밀하게)
                one = self._edge_run(sk, pilot_hit, *bore)
                if one is None:
                    diag["reason"] = "파일럿 끝 못 찾음"
                    return None, diag
                lo, hi, side = one
                m_p = hi - PILOT_END_R if side < 0 else lo + PILOT_END_R
                pil = (lo, hi)
                diag.setdefault("one_sided", []).append(k)
            else:
                m_p = (pil[0] + pil[1]) / 2
            # 투영 보정: 빔(−z_G) 방향으로 본 두 중심은 깊이가 D(파일럿 끝 − 패드 앞면, 약 34 mm) 다르다. 허브 축에 수직한
            # 어긋남 = 투영 어긋남 + k·D (허브 축 a ≈ (k_x, k_y, 1), d⊥ = d − a(a·d))
            D = float(c_s + k_s * m_p) - d_pad
            e.append(m_p - m_b + k_s * D)
            diag.setdefault("tilt_mrad", []).append(round(float(k_s) * 1000, 3))
            diag.setdefault("tilt_corr_mm", []).append(round(float(k_s * D) * 1000, 4))
            # 진단(2026-12-01): 휠 쪽(보어 현 중점)과 허브 쪽(파일럿 현 중점)을 따로 남겨 정답과 각각 비교한다
            diag.setdefault("bore_mid_mm", []).append(round((bore[0] + bore[1]) / 2 * 1000, 4))
            diag.setdefault("pilot_mid_mm", []).append(round((pil[0] + pil[1]) / 2 * 1000, 4))
            diag.setdefault("pilot_edges_mm", []).append([round(pil[0] * 1000, 3), round(pil[1] * 1000, 3)])
            diag.setdefault("bore_edges_mm", []).append([round(bore[0] * 1000, 3), round(bore[1] * 1000, 3)])
            in_pil = pilot_hit & (sk > pil[0]) & (sk < pil[1])
            diag.setdefault("pilot_chord_mm", []).append(round((pil[1] - pil[0]) * 1000, 3))
            diag.setdefault("hub_gap_mm", []).append(round(float(np.median(dist[in_pil]) - d_pad - PAD_T + PILOT_LEN) * 1000, 2))
        return np.array(e), diag

    def measure(self, RG, oG, spin_G):
        """그리퍼 안 휠 자세 (R_GW, p_GW)와 진단값. 실패면 (None, None, 진단)."""
        data = self.scan(RG, oG)
        masks = []
        for _, h, _, d in data:                       # 패드 면만(허브 앞에서는 보어 너머 파일럿도 범위 안일 수 있다)
            d_pad = _pad_depth(h, d)
            masks.append(h & (np.abs(d - d_pad) < .003))
        pad = np.concatenate([p[m] for (_, _, p, _), m in zip(data, masks)])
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
        for (u, _, _, _), off, m in zip(data, self.offsets, masks):
            # 가운데를 지나는 가장 긴 '패드 없음' 구간 = 중심 보어. 경계는 맞음/없음 사이 중간
            best = self._gap_run(self.s + off @ u, m)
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
