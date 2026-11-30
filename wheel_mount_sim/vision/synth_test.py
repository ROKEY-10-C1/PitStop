"""WHEEL_MODE 합성 시험 (Isaac 없이, 2026-11-30): 누운 휠을 위에서 본 깊이 영상을 해석적으로 만들고 추정 오차를 잰다.

휠(바깥면 위): 웹 앞면, 너트 시트 원뿔(입구 22.4 → 목 13.4), 관통 구멍, 중심 보어 67.1, 스포크 사이 창 5개,
웹보다 높은 타이어 옆면, 벨트. 카메라는 웹 위 height에서 tilt_deg 안으로 기울고 offset 안으로 어긋난다.
실제 렌더(Isaac) 확인 전에 알고리즘이 맞는지, 깊이 잡음에 얼마나 민감한지 본다.

    python3 wheel_mount_sim/vision/synth_test.py [--n 200] [--noise-mm 1.0] [--height .45]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import vision_config as cfg  # noqa: E402
from evaluator import evaluate  # noqa: E402
from wheel_mode import estimate_wheel  # noqa: E402

BELT_Z = -.06            # 휠 로컬 원점 기준 벨트 높이(누운 휠 아래)
TIRE_TOP_Z = .10         # 타이어 옆면 위(웹 앞면 0.060보다 높음)
RIM_FLANGE_Z = .035
NECK_R, MOUTH_R = cfg.LUG_HOLE_DIAMETER / 2, cfg.SEAT_MOUTH_DIAMETER / 2


def height(x, y, spin):
    """휠 로컬 좌표(x, y)의 위 표면 높이."""
    r = np.hypot(x, y)
    a = np.arctan2(y, x)
    h = np.full(x.shape, BELT_Z)
    h[r < .316] = TIRE_TOP_Z
    h[r < .215] = RIM_FLANGE_Z
    web = r < .19
    h[web] = cfg.WHEEL_WEB_FRONT_Z
    # 스포크 사이 창(구멍 사이 각도, 반경 0.085–0.17)
    rel = (a - spin - np.radians(36.) + np.pi / 5) % (2 * np.pi / 5) - np.pi / 5
    window = (r > .085) & (r < .17) & (np.abs(rel) < np.radians(14.))
    h[window] = BELT_Z
    for i in range(cfg.COUNT):
        hx, hy = cfg.PCD / 2 * np.cos(spin + i * 2 * np.pi / 5), cfg.PCD / 2 * np.sin(spin + i * 2 * np.pi / 5)
        d = np.hypot(x - hx, y - hy)
        cone = d < MOUTH_R
        h[cone] = np.minimum(h[cone], cfg.WHEEL_SEAT_NECK_Z + (d[cone] - NECK_R) / (MOUTH_R - NECK_R) *
                             (cfg.WHEEL_WEB_FRONT_Z - cfg.WHEEL_SEAT_NECK_Z))
        h[d < NECK_R] = BELT_Z
    h[r < cfg.CENTRE_BORE / 2] = BELT_Z
    return h


def rot(axis, deg):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    a = np.radians(deg)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def render(spin, cam_R, cam_p, k, size=(480, 640), noise=0., rng=None):
    """카메라 광학 프레임 깊이(m). cam_R: 광학 → 휠 로컬 회전, cam_p: 카메라 위치(휠 로컬)."""
    h, w = size
    v, u = np.mgrid[0:h, 0:w]
    d = np.stack(((u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], np.ones((h, w))), -1)
    dw = d @ cam_R.T
    t = (cfg.WHEEL_WEB_FRONT_Z - cam_p[2]) / dw[..., 2]
    for _ in range(4):                              # 높이장과 광선 교점(거의 수직 광선이라 몇 번이면 수렴)
        x, y = cam_p[0] + t * dw[..., 0], cam_p[1] + t * dw[..., 1]
        t = (height(x, y, spin) - cam_p[2]) / dw[..., 2]
    depth = t                                       # 광학 z = 1인 광선이라 t가 곧 깊이
    if noise:
        depth = depth + rng.normal(0, noise, depth.shape)
    return depth.astype(np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--noise-mm", type=float, default=1.0)
    ap.add_argument("--height", type=float, default=.45)
    ap.add_argument("--tilt-deg", type=float, default=3.)
    ap.add_argument("--offset", type=float, default=.03)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    k = np.array([[615., 0, 320.], [0, 615., 240.], [0, 0, 1]])
    down = np.array([[1., 0, 0], [0, -1., 0], [0, 0, -1.]])     # 광학(x 오른쪽, y 아래, z 앞) → 위에서 내려다봄
    rows = []
    for i in range(a.n):
        spin = rng.uniform(0, 2 * np.pi)
        cam_R = rot(rng.normal(size=3), rng.uniform(0, a.tilt_deg)) @ down
        cam_p = np.array([*rng.uniform(-a.offset, a.offset, 2), cfg.WHEEL_WEB_FRONT_Z + a.height])
        depth = render(spin, cam_R, cam_p, k, noise=a.noise_mm / 1000, rng=rng)
        res = estimate_wheel(None, depth, k, outward=cam_R.T @ np.array([0, 0, 1.]))
        holes = np.array([[cfg.PCD / 2 * np.cos(spin + j * 2 * np.pi / 5), cfg.PCD / 2 * np.sin(spin + j * 2 * np.pi / 5),
                           cfg.WHEEL_WEB_FRONT_Z] for j in range(cfg.COUNT)])
        truth_cam = (holes - cam_p) @ cam_R                        # 휠 로컬 → 광학
        out = cam_R.T @ np.array([0, 0, 1.])
        if not res.valid:
            rows.append((False, np.nan, np.nan, np.nan, res.processing_time, res.failure_reason))
            continue
        e = evaluate(res, truth_cam, out)
        lateral = e["delta"] - (e["delta"] @ out) * out
        rows.append((True, np.linalg.norm(lateral) * 1000, abs(e["delta"] @ out) * 1000, e["phase_error"],
                     res.processing_time, res.quality))
    ok = [r for r in rows if r[0]]
    print(f"WHEEL_MODE 합성 {a.n}회: 성공 {len(ok)}/{a.n}, 높이 {a.height} m, 기울기 ≤{a.tilt_deg}°, 깊이 잡음 {a.noise_mm} mm")
    fails = {}
    for r in rows:
        if not r[0]:
            fails[r[5]] = fails.get(r[5], 0) + 1
    if fails:
        print("  실패:", fails)
    if ok:
        arr = np.array([r[1:5] for r in ok], float)
        for j, name in enumerate(("중심 옆 오차 mm", "중심 높이 오차 mm", "회전각 오차 °", "처리 시간 s")):
            v = arr[:, j]
            print(f"  {name}: 중앙 {np.median(v):.4f}, p95 {np.percentile(v, 95):.4f}, 최대 {v.max():.4f}")


if __name__ == "__main__":
    main()
