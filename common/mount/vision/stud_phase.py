"""스터드 위상 측정(2026-12-01, 후보 C 측정만 시험): 허브 앞에서 손목 D405 깊이 영상으로 휠 볼트 구멍 너머 스터드 끝을 보고,
허브 축 둘레 스터드 위상을 구한다. 정답은 쓰지 않는다 — 입력은 모두 측정값·설계값이다.

입력
  depth, k, R_cam, p_cam   D405 깊이(광학 z, m)·내부 행렬·카메라 World 자세(로봇이 아는 그리퍼 자세 × 장착 오프셋)
  RG, oG                   그리퍼 자세(로봇)
  R_GW, p_GW               그리퍼 안 휠 자세(레이저, 회전각은 집을 때 카메라)
  e_G, n_G, gap            허브 앞 레이저: 휠→허브 옆 어긋남(G), 허브 축(G), 휠 결합면–허브 면 거리
  studs                    설계: 허브 프레임 스터드 중심(x, y) 5개
원리
  1. 깊이 화소를 G 좌표 점으로 되돌린다.
  2. 허브 축 방향 높이로 나눈다: 허브 면(가장 깊음)과 스터드 끝면(허브 면 + 돌출 30 mm). 구멍 너머로만 보인다.
  3. 스터드 끝 화소 중 더 깊은 면(모따기·몸통·허브 면)과 붙은 것 = 스터드 끝의 진짜 가장자리(디스크에 가려 생긴 경계는 뺀다).
  4. 가장자리 점들에 '반경 r, 설계 패턴(PCD 위 5개)'을 위상 φ만 바꿔 맞춘다(격자 + 다듬기).
     빈 자리도 증거로 쓴다(2026-12-03): 그 φ라면 스터드 끝이 덮어야 할 자리에 더 깊은 면(허브 면 등)이 보이면 벌점.
     짧은 호 하나만 보일 때 호 반대편에 중심을 둔 거울 답(+5.5° → −5.25°)이 이 벌점으로 떨어진다.
     1등과 (3° 넘게 떨어진) 2등 후보의 비용 차이가 작으면 애매한 측정으로 보고 None을 돌려준다(탐색으로 넘어가게).
  5. 위상 오차 = 휠 구멍 위상(휠 x) − 허브 스터드 위상(허브 x), 72° 주기.
"""
import math

import numpy as np

USD_FROM_OPTICAL = np.diag([1., -1., -1.])
PAD_FRONT_Z, PAD_T, STUD_PROJ = .060, .014, .030
CONTRA_MARGIN = .0005      # 스터드 끝 원 안쪽 이 만큼(모따기 경계 여유) 안에 더 깊은 점이 있으면 모순
CONTRA_WEIGHT = 1e-6       # 모순 점 1개당(가장자리 점 수로 나눔) 비용 = (1 mm)²
CONTRA_MAX_PTS = 4000      # 깊은 점이 많으면 고르게 줄여 쓴다(계산량)
AMBIG_SEP_DEG = 3.         # 이보다 떨어진 후보 중 최선을 2등으로 본다
AMBIG_RATIO = 1.5          # 2등 비용 / 1등 비용이 이보다 작으면 애매 → None


def measure(depth, k, R_cam, p_cam, RG, oG, R_GW, p_GW, e_G, n_G, gap, studs, tol=.0015):
    """허브 앞 스터드 위상: 손목 D405 깊이에서 볼트 구멍 너머 스터드 끝 가장자리 점을 고르고(스터드 끝면 높이 ± tol, 더 깊은
    면과 붙은 점), 레이저로 아는 허브 중심·축(e_G, n_G)과 스터드 설계 배열(studs, PCD·72°)의 회전각 φ를 격자로 맞춘다
    (0.25° → 0.05° → 0.01°). 반환 (휠 구멍 위상 − 스터드 위상 °, 72° 주기 대표값 | None, 진단)."""
    import cv2
    d = np.asarray(depth, np.float64)
    h, w = d.shape
    v, u = np.mgrid[0:h, 0:w]
    ok = np.isfinite(d) & (d > .03) & (d < .6)
    x = (u - k[0, 2]) * d / k[0, 0]
    y = (v - k[1, 2]) * d / k[1, 1]
    P_opt = np.stack([x, y, d], -1)
    P_w = P_opt @ (R_cam @ USD_FROM_OPTICAL).T + p_cam            # World
    P_G = (P_w - oG) @ RG                                            # G
    n = np.asarray(n_G, float) / np.linalg.norm(n_G)
    w_z = R_GW[:, 2]
    front = p_GW + w_z * PAD_FRONT_Z                                 # 휠 패드 앞면 중심(레이저)
    mating = front - w_z * PAD_T                                     # 결합면(허브 쪽)
    c = mating + np.array([e_G[0], e_G[1], 0.])                      # 허브 축 위 점(옆 어긋남 반영)
    hub_face = c - n * gap
    tip_plane = hub_face + n * STUD_PROJ
    a = (P_G - tip_plane) @ n                                        # 스터드 끝면 기준 축 방향 높이
    a_hub = (P_G - hub_face) @ n
    e1 = np.array([1., 0., 0.]) - n * n[0]
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    q = P_G - c
    q2 = np.stack([q @ e1, q @ e2], -1)
    rad = np.hypot(q2[..., 0], q2[..., 1])
    pcd_r = float(np.mean([math.hypot(*s[:2]) for s in studs]))
    ring = ok & (np.abs(rad - pcd_r) < .012)
    tip = ring & (np.abs(a) < tol)
    hub = ring & (np.abs(a_hub) < .002)
    deeper = ring & (a < -tol)                       # 스터드 끝보다 깊은 면(모따기·몸통 옆·허브 면). 디스크는 더 얕아 빠진다
    diag = dict(tip_px=int(tip.sum()), hub_px=int(hub.sum()))
    if tip.sum() < 30:
        diag["reason"] = "스터드 끝이 안 보임"
        return None, diag
    deep_d = cv2.dilate(deeper.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    edge = tip & deep_d
    diag["edge_px"] = int(edge.sum())
    if edge.sum() < 15:
        diag["reason"] = "스터드 가장자리 부족"
        return None, diag
    pts = q2[edge]
    deep_pts = q2[deeper]                                            # 스터드 끝보다 깊게 보이는 점 = 그 자리엔 스터드가 없다
    if len(deep_pts) > CONTRA_MAX_PTS:
        deep_pts = deep_pts[np.linspace(0, len(deep_pts) - 1, CONTRA_MAX_PTS).astype(int)]
    alpha = np.array([math.atan2(s[1], s[0]) for s in studs])
    rr = np.array([math.hypot(s[0], s[1]) for s in studs])

    def contra(cx, cy, r):
        if not len(deep_pts):
            return 0
        dd = np.hypot(deep_pts[:, :1] - cx, deep_pts[:, 1:] - cy).min(1)
        return int((dd < r - CONTRA_MARGIN).sum())

    def cost(phi, r):
        cx = rr * np.cos(phi + alpha)
        cy = rr * np.sin(phi + alpha)
        dist = np.hypot(pts[:, :1] - cx, pts[:, 1:] - cy).min(1)
        fit = float(np.mean((dist - r) ** 2))
        return fit + CONTRA_WEIGHT * contra(cx, cy, r) / len(pts), dist
    best = None
    phis = np.radians(np.arange(0., 72., .25))
    per_phi = np.empty(len(phis))
    for i, phi in enumerate(phis):
        per_phi[i] = np.inf
        for r in (.0045, .005, .0055, .006):
            c_, _ = cost(phi, r)
            per_phi[i] = min(per_phi[i], c_)
            if best is None or c_ < best[0]:
                best = (c_, phi, r)
    c_best, phi, r = best
    sep = np.abs((np.degrees(phis - phi) + 36.) % 72. - 36.)
    second = float(per_phi[sep > AMBIG_SEP_DEG].min())
    ratio = second / max(c_best, 1e-12)
    diag["ambig_ratio"] = round(ratio, 2)
    if ratio < AMBIG_RATIO:
        diag["reason"] = "스터드 위상 애매(1·2등 후보 비용 비 %.2f)" % ratio
        return None, diag
    for step_phi, step_r in ((np.radians(.05), .0002), (np.radians(.01), .00005)):   # 다듬기
        for _ in range(30):
            cands = [(cost(phi + i * step_phi, r + j * step_r)[0], phi + i * step_phi, r + j * step_r)
                     for i in (-1, 0, 1) for j in (-1, 0, 1)]
            c_, p2, r2 = min(cands)
            if p2 == phi and r2 == r:
                break
            phi, r = p2, r2
    c_, dist = cost(phi, r)
    wx = R_GW[:, 0]
    wheel_phi = math.atan2(wx @ e2, wx @ e1)
    err = (math.degrees(wheel_phi - phi) + 36.) % 72. - 36.
    fit_only = float(np.mean((dist - r) ** 2))
    diag.update(r_mm=round(r * 1000, 3), rms_um=round(math.sqrt(fit_only) * 1e6, 1), hub_phi_deg=round(math.degrees(phi), 3),
                contra_px=contra(rr * np.cos(phi + alpha), rr * np.sin(phi + alpha), r), deep_px=int(len(deep_pts)))
    return err, diag
