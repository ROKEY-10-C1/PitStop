"""WHEEL_MODE: 벨트 위 타이어의 체결 구멍 5개로 휠 중심·회전각(구멍 위치)을 잰다 (장착 로봇, 2026-11-30).

visual_pose_sim FASTEN_MODE(스터드 끝면)의 패턴 맞춤(rigid_fit·pattern_angle·72° 비교)을 그대로 쓰고, 특징점 찾기만 구멍에
맞게 바꿨다. 깊이 영상 기준(웹 앞면보다 깊은 둥근 자리 = 너트 시트 + 관통 구멍)이라 휠 무늬·조명에 덜 민감하다.

1. 구멍 후보: 깊이 top-hat(국소 열림보다 hole_relief 넘게 먼 자리) → 연결 성분 → 타원 맞춤, 지름(그 깊이에서 m)·둥근 정도 검사.
2. 후보마다 둘레 고리(ring_inner~outer)의 웹 앞면 점으로 국소 평면을 맞추고, 타원 중심 광선과 그 평면의 교점 = 구멍 중심(웹 앞면).
3. 후보 중 5개(부족하면 4·3개) 조합을 PCD 114.3 모델에 맞춰 RMSE·현 길이 오차가 가장 작은 것을 고른다.
출력 PoseResult(카메라 광학 프레임): position = 구멍 패턴 중심(웹 앞면), +Z = 바깥면 법선(카메라 쪽), pattern_rotation = 72° 주기 회전각.
wheel_origin(result)는 장착 셀 휠 몸체 원점(웹 앞면에서 60 mm 안쪽).
"""
from itertools import combinations
from time import perf_counter

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

import vision_config as cfg
from pose_estimator import PoseResult, pattern_angle, rays, rigid_fit

SUBSETS = {n: tuple((0, *rest) for rest in combinations(range(1, cfg.COUNT), n - 1)) for n in (3, 4, 5)}


def _plane(points):
    c = points.mean(axis=0)
    n = np.linalg.svd(points - c, full_matrices=False)[2][-1]
    return c, n, (points - c) @ n


def hole_candidates(depth, k, s):
    """깊이 top-hat으로 구멍 자리 찾기 → [(타원, 픽셀 수)]."""
    valid = np.isfinite(depth) & (depth >= s.minimum_depth) & (depth <= s.maximum_depth)
    if not valid.any():
        return [], valid
    z = float(np.median(depth[valid]))
    f = max(k[0, 0], k[1, 1])
    size = int(np.clip(2 * round(1.3 * cfg.SEAT_MOUTH_DIAMETER * f / z) + 1, 9, 151))
    surface = np.where(valid, depth, s.maximum_depth).astype(np.float32)
    # 깊이 잡음(D455 0.45 m에서 약 0.5 mm, 2026-11-30 합성 시험: 1 mm면 거짓 후보가 많아지고 2 mm면 0개)을 줄인 뒤 찾는다.
    # 구멍 중심은 둘레 고리의 원 깊이로 맞추므로(hole_center) 여기 거르기는 후보 찾기에만 쓴다
    for _ in range(s.median_passes):
        surface = cv2.medianBlur(surface, 5)
    relief = cv2.morphologyEx(surface, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size)))
    mask = (relief >= s.hole_relief).astype(np.uint8)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    out = []
    for c in contours:
        if len(c) < 8:
            continue
        ellipse = cv2.fitEllipse(c)
        (u, v), (a, b), _ = ellipse
        if min(a, b) / max(a, b) < s.roundness:
            continue
        ui, vi, r = int(round(u)), int(round(v)), int(max(a, b))
        box = (slice(max(vi - r, 0), vi + r + 1), slice(max(ui - r, 0), ui + r + 1))
        around = depth[box][valid[box] & (mask[box] == 0)]     # 구멍 둘레의 웹 앞면 깊이
        zf = float(np.median(around)) if around.size else z
        diameter = max(a, b) * zf / f
        if s.diameter_low <= diameter <= s.diameter_high:
            out.append(ellipse)
    return out, valid


def hole_center(ellipse, depth, k, valid, s):
    """둘레 고리의 웹 앞면으로 국소 평면 → 타원 중심 광선과의 교점."""
    (u, v), (a, b), _ = ellipse
    h, w = depth.shape
    f = max(k[0, 0], k[1, 1])
    zc = np.nanmedian(depth[valid]) if valid.any() else 1.
    r_out = int(np.ceil(s.ring_outer * f / zc)) + 2
    y0, y1, x0, x1 = max(int(v) - r_out, 0), min(int(v) + r_out + 1, h), max(int(u) - r_out, 0), min(int(u) + r_out + 1, w)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    patch, ok = depth[y0:y1, x0:x1], valid[y0:y1, x0:x1]
    px = np.column_stack((xx[ok], yy[ok])).astype(float)
    pts = rays(px, k) * patch[ok][:, None]
    centre_ray = rays(np.array([[u, v]], float), k)[0]
    # 고리: 광선 중심 근처 거리로 고름(웹 앞면 점만: 고리 안에서 가장 가까운 층)
    approx = centre_ray * np.median(pts[:, 2]) if len(pts) else centre_ray
    d = np.linalg.norm(pts - approx, axis=1) if len(pts) else np.zeros(0)
    ring = pts[(d >= s.ring_inner) & (d <= s.ring_outer)]
    if len(ring) < 12:
        return None
    near = ring[ring[:, 2] <= np.percentile(ring[:, 2], 60) + .002]
    if len(near) < 9:
        return None
    c, n, res = _plane(near)
    if n @ c > 0:
        n = -n                                       # 법선을 카메라 쪽(바깥면)으로
    # 타원 윤곽은 웹 앞면보다 hole_relief 깊은 원뿔 위에 있다. 그 높이의 평면과 교점을 구하고 법선 따라 앞면으로 올린다
    # (앞면 평면과 바로 교점을 구하면 카메라 축에서 먼 구멍일수록 축 쪽으로 끌려 30 mm 어긋난 카메라에서 0.25 mm 쏠렸다)
    level = s.hole_relief
    cl = c - n * level
    t = (cl @ n) / (centre_ray @ n)
    return centre_ray * t + n * level, n, float(np.sqrt(np.mean(res ** 2)))


def select_pattern(points, outward, s):
    """후보 점들 중 PCD 모델에 가장 잘 맞는 5(→4→3)개 조합."""
    best = None
    idx = range(len(points))
    for count in (5, 4, 3):
        for ids in combinations(idx, count):
            p = points[list(ids)]
            centre = p.mean(axis=0)
            ang = np.arctan2(*(p - centre)[:, :2].T[::-1])
            order = np.argsort(ang)
            # 회전 방향(카메라에서 보면 뒤집힐 수 있음) × 시작점(일부만 보일 때 어느 구멍이 0번인지) × 빠진 구멍 배치
            orders = [np.roll(o, r) for o in (order, order[::-1]) for r in range(count)]
            for o in orders:
                q, qids = p[o], tuple(np.array(ids)[o])
                for subset in SUBSETS[count]:
                    fit = rigid_fit(q, cfg.PATTERN[list(subset)], outward)
                    if fit is None:
                        continue
                    c_, rotation, err = fit
                    rmse = float(np.sqrt(np.mean(err ** 2)))
                    if rmse > s.pattern_rmse_limit or err.max() > s.chord_tolerance:
                        continue
                    if best is None or rmse < best[-1]:
                        best = (c_, rotation, qids, subset, q, rmse)
        if best is not None:
            return best
    return None


def estimate_wheel(rgb, depth, k, timestamp=0, settings=cfg.WheelSettings(), outward=np.array([0., 0., -1.])):
    """outward: 바깥면 법선의 대략 방향(카메라 광학 프레임). 위에서 내려다보면 카메라 쪽(−Z)."""
    tic = perf_counter()
    result = PoseResult(cfg.ObservationMode.WHEEL, timestamp, cfg.OPTICAL)
    ellipses, valid = hole_candidates(depth, k, settings)
    feats = []
    for e in ellipses:
        hc = hole_center(e, depth, k, valid, settings)
        if hc is not None and all(np.linalg.norm(hc[0] - q[0]) > .005 for q in feats):
            feats.append(hc)
    feats = sorted(feats, key=lambda q: q[2])[:settings.max_candidates]
    result.detected_feature_count = len(feats)
    if len(feats) < 3:
        result.failure_reason = "구멍 후보 3개 미만 (%d)" % len(feats)
        result.processing_time = perf_counter() - tic
        return result
    points = np.array([q[0] for q in feats])
    match = select_pattern(points, outward, settings)
    if match is None:
        result.failure_reason = "PCD 패턴 맞춤 실패 (후보 %d)" % len(feats)
        result.processing_time = perf_counter() - tic
        return result
    centre, rotation, ids, subset, measured, rmse = match
    result.position_xyz = centre
    result.orientation_quaternion = Rotation.from_matrix(rotation).as_quat()
    result.normal_vector = rotation[:, 2]
    result.pattern_rotation = pattern_angle(rotation)
    result.measured_feature_points = measured
    result.measured_indices = tuple(subset)
    result.fitted_feature_points = cfg.PATTERN @ rotation.T + centre
    result.pattern_rmse = rmse
    result.plane_rmse = float(np.mean([feats[i][2] for i in ids]))
    result.detected_feature_count = len(ids)
    result.quality = "FULL" if len(ids) == cfg.COUNT else "PARTIAL"
    result.valid = True
    result.processing_time = perf_counter() - tic
    return result


def wheel_origin(result):
    """장착 셀 휠 몸체 원점 = 웹 앞면 패턴 중심에서 바깥면 법선 반대로 WHEEL_FACE_TO_ORIGIN(60 mm)."""
    return result.position_xyz - result.normal_vector * cfg.WHEEL_FACE_TO_ORIGIN
