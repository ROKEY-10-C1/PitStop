"""FASTEN_MODE geometry. This module only receives camera observations and calibration."""

from collections import Counter
from dataclasses import dataclass, replace
from itertools import combinations
from time import perf_counter

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from wheel_fasten_sim import config as cfg


@dataclass
class Feature:
    ellipse: tuple
    point: np.ndarray
    roi: np.ndarray
    plane_rmse: float
    samples: np.ndarray
    search_box: tuple | None = None


@dataclass
class PoseResult:
    observation_mode: cfg.ObservationMode
    timestamp: int
    frame_id: str
    position_xyz: np.ndarray | None = None
    orientation_quaternion: np.ndarray | None = None
    normal_vector: np.ndarray | None = None
    pattern_rotation: float | None = None
    measured_feature_points: np.ndarray | None = None
    fitted_feature_points: np.ndarray | None = None
    pcd_diameter: float | None = None
    plane_rmse: float | None = None
    pattern_rmse: float | None = None
    detected_feature_count: int = 0
    processing_time: float = 0.
    valid: bool = False
    failure_reason: str = ""
    features: tuple = ()
    measured_indices: tuple = ()
    quality: str = "INVALID"
    diagnostics: str = ""
    refined_count: int = 0
    weighted_fit: bool = False
    initial_stud_count: int = 0
    recovered_stud_count: int = 0

    @property
    def reference_frame_type(self):
        return cfg.REFERENCE[self.observation_mode]


def rays(pixels, k):
    return np.column_stack(((pixels[:, 0] - k[0, 2]) / k[0, 0],
                            (pixels[:, 1] - k[1, 2]) / k[1, 1], np.ones(len(pixels))))


def project(points, k):
    image = points @ k.T
    out = np.full((len(points), 2), np.nan)
    np.divide(image[:, :2], image[:, 2:], out=out, where=image[:, 2:] > 0)
    return out


def plane(points):
    center = points.mean(axis=0)
    normal = np.linalg.svd(points - center, full_matrices=False)[2][-1]
    residual = (points - center) @ normal
    return center, normal, residual


def sample_cap(ellipse, depth, k, settings, rejected, search_box=None):
    (u, v), (a, b), degrees = ellipse
    radius = max(a, b) / 2
    x0, y0 = max(0, int(u - radius)), max(0, int(v - radius))
    x1, y1 = min(depth.shape[1], int(u + radius) + 2), min(depth.shape[0], int(v + radius) + 2)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    angle = np.deg2rad(degrees)
    c, s = np.cos(angle), np.sin(angle)
    x, y = xx - u, yy - v
    inside = ((2 * (c*x + s*y) / a)**2 + (2 * (-s*x+c*y) / b)**2) <= settings.roi_fraction**2
    z = depth[yy, xx]
    mask = inside & np.isfinite(z) & (z >= settings.minimum_depth) & (z <= settings.maximum_depth)
    if np.count_nonzero(mask) < max(6, .75 * np.count_nonzero(inside)):
        rejected["깊이"] += 1
        return None
    pixels = np.column_stack((xx[mask], yy[mask]))
    xyz = rays(pixels, k) * z[mask, None]
    median = np.median(xyz[:, 2])
    # First discard hole-wall discontinuities before fitting the cap plane.
    contiguous = np.abs(xyz[:, 2] - median) <= settings.depth_cap_relief * 2
    if np.count_nonzero(contiguous) < max(6, .8 * len(xyz)):
        rejected["깊이"] += 1
        return None
    xyz, pixels = xyz[contiguous], pixels[contiguous]
    center, normal, residual = plane(xyz)
    keep = np.abs(residual) <= settings.cap_plane_rmse_limit
    if keep.sum() < max(6, .8 * len(xyz)):
        rejected["평면"] += 1
        return None
    center, normal, residual = plane(xyz[keep])
    ray = rays(np.array([[u, v]]), k)[0]
    denom = normal @ ray
    if abs(denom) < .3:
        rejected["평면"] += 1
        return None
    distance = (normal @ center) / denom
    major = np.array([c, s]) * a if a >= b else np.array([-s, c]) * b
    # Intersect both major-axis endpoints with the sampled plane for a metric diameter.
    ends = rays(np.array([u, v]) + np.array([-.5, .5])[:, None] * major, k)
    cosines = ends @ normal
    if np.any(np.abs(cosines) < .2):
        rejected["평면"] += 1
        return None
    diameter = np.linalg.norm(np.diff(ends * ((center @ normal) / cosines)[:, None], axis=0))
    if abs(diameter - cfg.FACE_DIAMETER) > settings.diameter_tolerance:
        rejected["직경"] += 1
        return None
    rmse = float(np.sqrt(np.mean(residual**2)))
    if rmse > settings.cap_plane_rmse_limit:
        rejected["평면"] += 1
        return None
    if not settings.minimum_depth <= distance <= settings.maximum_depth:
        rejected["깊이"] += 1
        return None
    return Feature(ellipse, distance * ray, pixels[keep], rmse, xyz[keep], search_box)


def rgb_edges(rgb):
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    lo, hi = np.percentile(gray[::4, ::4], (15, 95))
    contrast = max(25., hi - lo)
    return cv2.Canny(gray, .19 * contrast, .45 * contrast)


def depth_cap_regions(depth, k, settings):
    valid = np.isfinite(depth) & (depth >= settings.minimum_depth) & (depth <= settings.maximum_depth)
    h, w = depth.shape
    central = np.s_[h//4:3*h//4:8, w//4:3*w//4:8]
    distances = depth[central][valid[central]]
    if not distances.size:
        distances = depth[::8, ::8][valid[::8, ::8]]
    if not distances.size:
        return
    diameter_px = cfg.FACE_DIAMETER * max(k[0, 0], k[1, 1]) / np.median(distances)
    size = int(np.clip(2 * round(.8 * diameter_px) + 1, 7, 35))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    # Test both local depth polarities. The opening search also examines layers
    # inside the seat, regardless of the depth of the outer wheel face.
    surface = np.where(valid, depth, settings.maximum_depth).astype(np.float32, copy=False)
    for operation in (cv2.MORPH_BLACKHAT, cv2.MORPH_TOPHAT):
        relief = cv2.morphologyEx(surface, operation, kernel)
        yield (valid & (relief >= settings.depth_cap_relief)).astype(np.uint8)


def ellipse_candidates(contour_image, k, settings, diameter):
    contours, _ = cv2.findContours(contour_image, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    max_axis = 1.6 * max(k[0, 0], k[1, 1]) * diameter / settings.minimum_depth
    candidates = []
    for contour in contours:
        if len(contour) < 8:
            continue
        ellipse = cv2.fitEllipse(contour)
        _, (a, b), _ = ellipse
        if not settings.minimum_minor_axis_px <= min(a, b) or max(a, b) > max_axis or min(a, b) / max(a, b) < .4:
            continue
        fill = cv2.contourArea(contour) / (np.pi * a * b / 4)
        if .65 <= fill <= 1.25:
            candidates.append((abs(fill - 1.), ellipse))
    return [ellipse for _, ellipse in sorted(candidates, key=lambda entry: entry[0])]


def sample_candidates(proposals, depth, k, settings, rejected):
    features = []
    for ellipse, box in proposals[:settings.max_candidates * 4]:
        feature = sample_cap(ellipse, depth, k, settings, rejected, box)
        if feature is not None and all(np.linalg.norm(feature.point - f.point) >= .002 for f in features):
            features.append(feature)
        if len(features) == settings.max_candidates:
            break
    return tuple(features)


def cap_from_opening(ellipse, depth, k, settings):
    """Yield compact depth layers inside an RGB opening, near or far."""
    (u, v), axes, angle = ellipse
    radius = int(np.ceil(max(axes) / 2)) + 1
    x0, y0 = max(0, int(u)-radius), max(0, int(v)-radius)
    patch = depth[y0:int(v)+radius+1, x0:int(u)+radius+1]
    if patch.size == 0:
        return
    box = (x0, y0, x0 + patch.shape[1], y0 + patch.shape[0])
    inside = np.zeros(patch.shape, np.uint8)
    cv2.ellipse(inside, ((u-x0, v-y0), axes, angle), 1, -1)
    valid = (inside != 0) & np.isfinite(patch) & (patch >= settings.minimum_depth) & (patch <= settings.maximum_depth)
    if np.count_nonzero(valid) < 12:
        return
    values = patch[valid]
    opening = max(axes) * np.median(values) / min(k[0, 0], k[1, 1])
    if not cfg.FACE_DIAMETER <= opening <= cfg.SEAT_MOUTH_DIAMETER + settings.diameter_tolerance:
        return
    band = settings.depth_cap_relief
    levels, counts = np.unique(np.rint(values / band).astype(int), return_counts=True)
    for index in np.argsort(counts)[-3:][::-1]:
        layer = (valid & (np.abs(patch - levels[index] * band) <= band)).astype(np.uint8)
        contours, _ = cv2.findContours(layer, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for cap in contours:
            if len(cap) < 8:
                continue
            (x, y), cap_axes, cap_angle = cv2.fitEllipse(cap)
            if min(cap_axes) < settings.minimum_minor_axis_px or min(cap_axes) / max(cap_axes) < .4:
                continue
            if np.hypot(x+x0-u, y+y0-v) > .35 * min(axes):
                continue
            yield ((x+x0, y+y0), cap_axes, cap_angle), box


MODEL_DISTANCES = np.linalg.norm(cfg.PATTERN[:, None] - cfg.PATTERN, axis=2)
# The first observed vertex may be called vertex zero by 72-degree symmetry.
MODEL_SUBSETS = {count: tuple((0, *rest) for rest in combinations(range(1, cfg.COUNT), count-1))
                 for count in range(3, cfg.COUNT+1)}


def ordered_pattern(points, outward_hint):
    center, normal, residual = plane(points)
    if normal @ outward_hint < 0:
        normal = -normal
    radial = points - center
    x = radial[0] - (radial[0] @ normal) * normal
    x /= np.linalg.norm(x)
    y = np.cross(normal, x)
    order = np.argsort(np.mod(np.arctan2(radial @ y, radial @ x) + 1e-8, 2*np.pi))
    return order, normal, float(np.sqrt(np.mean(residual**2)))


def rigid_fit(points, model, outward, weights=None):
    model_center = np.average(model, axis=0, weights=weights)
    measured_center = np.average(points, axis=0, weights=weights)
    centered_model = model - model_center
    if weights is not None:
        centered_model *= weights[:, None]
    u, _, vt = np.linalg.svd(centered_model.T @ (points-measured_center))
    rotation = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
    if rotation[:, 2] @ outward <= 0:
        return None
    center = measured_center - rotation @ model_center
    error = np.linalg.norm(model @ rotation.T + center - points, axis=1)
    return center, rotation, error


def fit_pattern(points, outward_hint):
    """Fit the evaluation-only full pattern in cyclic order."""
    order, outward, plane_rmse = ordered_pattern(points, outward_hint)
    center, rotation, error = rigid_fit(points[order], cfg.PATTERN, outward)
    fitted = cfg.PATTERN @ rotation.T + center
    diameter = 2 * np.linalg.norm(points - center, axis=1).mean()
    return center, rotation, order, fitted, diameter, plane_rmse, float(np.sqrt(np.mean(error**2)))


def common_cap_plane(features, settings):
    # Give each cap comparable weight even when its projected size differs.
    samples = np.concatenate([f.samples[np.linspace(0, len(f.samples)-1, min(12, len(f.samples)), dtype=int)]
                              for f in features])
    center, normal, residual = plane(samples)
    keep = np.abs(residual - np.median(residual)) <= settings.common_plane_limit
    if keep.sum() < .85 * len(samples):
        return None
    center, normal, _ = plane(samples[keep])
    errors = np.array([np.sqrt(np.mean(((f.samples-center) @ normal)**2)) for f in features])
    if np.max(errors) > settings.common_plane_limit:
        return None
    points = np.array([f.point for f in features])
    denominators = points @ normal
    if np.any(np.abs(denominators) < 1e-8):
        return None
    refined = points * ((center @ normal) / denominators)[:, None]
    if np.max(np.linalg.norm(refined - points, axis=1)) > settings.chord_tolerance:
        return None
    return refined, float(np.sqrt(np.mean(errors**2)))


def refine_cap_center(feature, initial, basis, depth, k, settings):
    """Measure a cap boundary below pixel resolution and fit a circle in 3D."""
    (u, v), (a, b), angle = feature.ellipse
    angles = np.arange(32) * (2*np.pi/32)
    radius = np.linspace(.60, 1.40, 17)
    c, s = np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))
    directions = np.column_stack((np.cos(angles)*a/2, np.sin(angles)*b/2))
    directions = directions @ np.array([[c, s], [-s, c]])
    pixels = np.array([u, v]) + directions[:, None] * radius[None, :, None]
    x0, y0 = np.maximum(0, np.floor(pixels.min(axis=(0, 1))).astype(int))
    x1, y1 = np.minimum(depth.shape[::-1], np.ceil(pixels.max(axis=(0, 1))).astype(int) + 1)
    if x1 <= x0 or y1 <= y0:
        return None
    uv = (pixels - (x0, y0)).astype(np.float32)
    patch = depth[y0:y1, x0:x1].astype(np.float32, copy=False)
    z = cv2.remap(patch, uv[..., 0], uv[..., 1], cv2.INTER_LINEAR,
                  borderMode=cv2.BORDER_CONSTANT, borderValue=float("nan"))
    normal = basis[:, 2]
    ray = rays(pixels.reshape(-1, 2), k).reshape(32, -1, 3)
    residual = np.abs(z * (ray @ normal) - initial @ normal)
    step = settings.cap_edge_step_m
    valid = np.isfinite(z) & (z >= settings.minimum_depth) & (z <= settings.maximum_depth)
    below = residual < step
    crossing = below[:, :-1] & ~below[:, 1:] & valid[:, :-1] & valid[:, 1:]
    rows = np.flatnonzero(valid[:, 0] & below[:, 0] & crossing.any(axis=1))
    if len(rows) < 16 or np.max(np.diff(np.r_[rows, rows[0]+32])) > 8:
        return None
    columns = crossing[rows].argmax(axis=1)
    low, high = residual[rows, columns], residual[rows, columns+1]
    fraction = (step - low) / (high - low)
    edge = pixels[rows, columns] + fraction[:, None] * (pixels[rows, columns+1] - pixels[rows, columns])
    edge_rays = rays(edge, k)
    denom = edge_rays @ normal
    if np.any(np.abs(denom) < .3):
        return None
    xyz = edge_rays * ((initial @ normal) / denom)[:, None]
    xy = (xyz - initial) @ basis[:, :2]
    matrix = np.column_stack((2 * xy, np.ones(len(xy))))
    distance_sq = np.sum(xy**2, axis=1)
    first = np.linalg.lstsq(matrix, distance_sq, rcond=None)[0][:2]
    radial = np.linalg.norm(xy - first, axis=1)
    keep = np.abs(radial - np.median(radial)) <= .0008
    kept_rows = rows[keep]
    if np.count_nonzero(keep) < 16 or np.max(np.diff(np.r_[kept_rows, kept_rows[0]+32])) > 8:
        return None
    center = np.linalg.lstsq(matrix[keep], distance_sq[keep], rcond=None)[0][:2]
    radial = np.linalg.norm(xy[keep] - center, axis=1)
    if (abs(radial.mean() - cfg.FACE_DIAMETER/2) > settings.circle_radius_tolerance_m
            or radial.std() > settings.circle_residual_limit_m
            or np.linalg.norm(center) > settings.circle_max_shift_m):
        return None
    return initial + basis[:, :2] @ center, len(kept_rows) / len(angles), float(radial.std())


def cap_fit_weights(features, edge_quality, settings):
    weights = []
    for feature, edge in zip(features, edge_quality):
        plane_noise = feature.plane_rmse / settings.cap_plane_rmse_limit
        # Keep unrefined measurements, but give well-sampled circles more influence.
        coverage, circle_noise = (.55, 0.) if edge is None else (
            .5 + .5 * edge[0], edge[1] / settings.circle_residual_limit_m)
        weights.append(coverage / (1 + plane_noise**2 + circle_noise**2))
    return np.clip(weights, settings.cap_weight_floor, 1.)


def cliques(neighbors, size, prefix=()):
    if not size:
        yield prefix
        return
    for i, (vertex, candidates) in enumerate(neighbors):
        if len(neighbors)-i < size:
            break
        remaining = [(j, linked) for j, linked in neighbors[i+1:] if j in candidates]
        yield from cliques(remaining, size-1, (*prefix, vertex))
def select_pattern(features, settings, rejected, minimum_count=3):
    if len(features) < minimum_count:
        return None
    points = np.array([f.point for f in features])
    distances = np.linalg.norm(points[:, None] - points, axis=2)
    chords = MODEL_DISTANCES[0, [1, 2]]
    adjacent = np.min(abs(distances[..., None] - chords), axis=2) <= settings.chord_tolerance
    neighbors = [(i, set(np.flatnonzero(row))) for i, row in enumerate(adjacent)]
    found_geometry = False
    for count in range(min(cfg.COUNT, len(points)), minimum_count-1, -1):
        best = None
        for indices in cliques(neighbors, count):
            indices = np.asarray(indices)
            raw = points[indices]
            order, outward, _ = ordered_pattern(raw, -raw.mean(axis=0))
            ids = indices[order]
            observed_distances = distances[np.ix_(ids, ids)]
            subsets = [subset for subset in MODEL_SUBSETS[count]
                       if np.max(np.abs(observed_distances - MODEL_DISTANCES[np.ix_(subset, subset)]))
                       <= settings.chord_tolerance]
            if not subsets:
                continue
            found_geometry = True
            shared = common_cap_plane([features[i] for i in ids], settings)
            if shared is None:
                rejected["공통 평면"] += 1
                continue
            measured, plane_rmse = shared
            for subset in subsets:
                fit = rigid_fit(measured, cfg.PATTERN[list(subset)], outward)
                if fit is None:
                    continue
                center, rotation, error = fit
                rmse = float(np.sqrt(np.mean(error**2)))
                if rmse > settings.pattern_rmse_limit or np.max(error) > settings.chord_tolerance:
                    rejected["정합"] += 1
                    continue
                if best is None or rmse < best[-1]:
                    best = center, rotation, ids, subset, measured, plane_rmse, rmse
        if best is not None:
            return best
    if not found_geometry:
        rejected["PCD 거리"] += 1
    return None


def detect_region(rgb, depth, k, settings, rejected, expected=None):
    ellipses = ellipse_candidates(rgb_edges(rgb), k, settings, cfg.SEAT_MOUTH_DIAMETER)
    if not ellipses:
        rejected["RGB 윤곽"] += 1
    bounded = ellipses[:settings.max_candidates * 4]
    rgb_features = sample_candidates([(ellipse, None) for ellipse in bounded], depth, k, settings, rejected)
    if expected is not None:
        close = tuple(f for f in rgb_features if np.linalg.norm(f.point - expected) <= settings.tracking_fast_distance)
        if close:
            return close, None
    else:
        full = select_pattern(rgb_features, settings, Counter(), minimum_count=cfg.COUNT)
        if full is not None:
            return rgb_features, full
    proposals = [proposal for ellipse in bounded for proposal in cap_from_opening(ellipse, depth, k, settings)]
    opening_features = sample_candidates(proposals, depth, k, settings, rejected)
    if expected is None and len(opening_features) >= cfg.COUNT:
        full = select_pattern(opening_features, settings, Counter(), minimum_count=cfg.COUNT)
        if full is not None:
            return opening_features, full
    proposals = []
    for region in depth_cap_regions(depth, k, settings):
        proposals.extend((ellipse, None) for ellipse in ellipse_candidates(
            region, k, settings, cfg.FACE_DIAMETER + settings.diameter_tolerance))
    merged = list(opening_features)
    for feature in (*sample_candidates(proposals, depth, k, settings, rejected), *rgb_features):
        if len(merged) >= settings.max_candidates:
            break
        if all(np.linalg.norm(feature.point - other.point) >= .002 for other in merged):
            merged.append(feature)
    features = tuple(merged)
    return features, None if expected is not None else select_pattern(features, settings, rejected)


def track_features(rgb, depth, k, predicted, settings, rejected):
    height, width = depth.shape
    features = []
    for point, uv in zip(predicted, project(predicted, k)):
        if not np.all(np.isfinite(uv)) or point[2] <= settings.minimum_depth:
            continue
        u, v = uv
        radius = settings.tracking_margin_px + cfg.SEAT_MOUTH_DIAMETER * max(k[0, 0], k[1, 1]) / (2*point[2])
        x0, x1 = max(0, int(u-radius)), min(width, int(u+radius)+1)
        y0, y1 = max(0, int(v-radius)), min(height, int(v+radius)+1)
        if min(x1-x0, y1-y0) < 8:
            continue
        local_k = k.copy()
        local_k[:2, 2] -= (x0, y0)
        candidates, _ = detect_region(rgb[y0:y1, x0:x1], depth[y0:y1, x0:x1], local_k,
                                      settings, rejected, expected=point)
        if not candidates:
            continue
        nearest = min(candidates, key=lambda candidate: np.linalg.norm(candidate.point-point))
        if np.linalg.norm(nearest.point-point) > settings.tracking_match_distance:
            continue
        (x, y), axes, angle = nearest.ellipse
        box = nearest.search_box
        if box is not None:
            box = tuple(a + b for a, b in zip(box, (x0, y0, x0, y0)))
        feature = replace(nearest, ellipse=((x+x0, y+y0), axes, angle),
                          roi=nearest.roi + (x0, y0), search_box=box)
        if all(np.linalg.norm(feature.point - other.point) >= .002 for other in features):
            features.append(feature)
    return tuple(features)


# 부분 배열(3~4개)에서 빠진 스터드를 깊이로 다시 찾는 단계. 기본은 끈다(2026-12-02): 허브 축이 돌던 원인은
# 허브 축 잠금으로 해결했고, 켬·끔 A/B(시드 1962232844 FL)에서 켜면 비전 실패가 위상 7.9°·안착 13.2 mm의
# 거짓 done으로 바뀌었다. 체결 시험 스크립트에서만 켜고, 잘못 잡은 점을 거르는 검사를 더한 뒤에 기본값을 바꾼다.
DEPTH_RECOVERY = False


def recover_missing_studs(features, match, depth, k, settings, rejected):
    """Use a partial pattern to locate depth samples, then require a measured five-point pattern."""
    center, rotation, ids, subset, *_ = match
    measured = [features[i] for i in ids]
    missing = [i for i in range(cfg.COUNT) if i not in subset]
    predicted = cfg.PATTERN[missing] @ rotation.T + center
    normal = rotation[:, 2]
    plane_distance = center @ normal
    height, width = depth.shape
    for point, (u, v) in zip(predicted, project(predicted, k)):
        if not np.isfinite([u, v]).all() or point[2] < settings.minimum_depth:
            return features, match
        fx, fy = k[0, 0], k[1, 1]
        radius_x = int(np.ceil(settings.recovery_search_radius_m * fx / point[2]))
        radius_y = int(np.ceil(settings.recovery_search_radius_m * fy / point[2]))
        x0, x1 = max(0, int(u) - radius_x), min(width, int(u) + radius_x + 1)
        y0, y1 = max(0, int(v) - radius_y), min(height, int(v) + radius_y + 1)
        if min(x1 - x0, y1 - y0) < 8:
            return features, match
        crop = depth[y0:y1, x0:x1]
        yy, xx = np.ogrid[y0:y1, x0:x1]
        projection = ((xx - k[0, 2]) * (normal[0] / fx)
                      + (yy - k[1, 2]) * (normal[1] / fy) + normal[2])
        valid = np.isfinite(crop) & (crop >= settings.minimum_depth) & (crop <= settings.maximum_depth)
        near_plane = np.abs(np.where(valid, crop, 0.) * projection - plane_distance) <= settings.recovery_plane_band_m
        contours, _ = cv2.findContours((valid & near_plane).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        candidates = []
        for contour in contours:
            if len(contour) < 8:
                continue
            (x, y), axes, angle = cv2.fitEllipse(contour)
            if min(axes) < settings.minimum_minor_axis_px:
                continue
            pixel = (x + x0, y + y0)
            offset = point[2] * np.hypot((pixel[0] - u) / fx, (pixel[1] - v) / fy)
            if offset <= settings.recovery_center_limit_m:
                candidate = sample_cap((pixel, axes, angle), depth, k, settings, rejected)
                if candidate is not None:
                    candidates.append(candidate)
        if not candidates:
            return features, match
        measured.append(min(candidates, key=lambda candidate: np.linalg.norm(candidate.point - point)))
    recovered = select_pattern(measured, settings, rejected, minimum_count=cfg.COUNT)
    if recovered is None:
        return features, match
    rejected["깊이 재검출"] += len(missing)
    return tuple(measured), recovered


def pattern_angle(rotation):
    """Azimuth modulo 72 degrees in the plane, from projected +X (or +Y near poles)."""
    normal = rotation[:, 2]
    anchor = np.eye(3)[int(abs(normal[0]) > .95)]
    x = anchor - (anchor @ normal) * normal
    x /= np.linalg.norm(x)
    y = np.cross(normal, x)
    return float(np.degrees(np.arctan2(y @ rotation[:, 0], x @ rotation[:, 0])) % cfg.PERIOD_DEG)


def estimate(mode, rgb, depth, k, timestamp, settings=cfg.DetectionSettings(), predicted=None):
    tic = perf_counter()
    result = PoseResult(mode, timestamp, cfg.OPTICAL)
    if mode != cfg.ObservationMode.FASTEN:
        result.failure_reason = "선택한 관측 모드는 아직 지원하지 않음"
        return result

    rejected = Counter()
    features, match = (), None
    if predicted is not None:
        features = track_features(rgb, depth, k, predicted, settings, rejected)
        match = select_pattern(features, settings, rejected)
    if match is None or len(match[2]) < cfg.COUNT:
        global_features, global_match = detect_region(rgb, depth, k, settings, rejected)
        if match is None or (global_match is not None and
                             (len(global_match[2]), -global_match[-1]) > (len(match[2]), -match[-1])):
            features, match = global_features, global_match
    if match is not None:
        result.initial_stud_count = len(match[2])
        if DEPTH_RECOVERY and result.initial_stud_count < cfg.COUNT:
            features, match = recover_missing_studs(features, match, depth, k, settings, rejected)
        result.recovered_stud_count = len(match[2]) - result.initial_stud_count
    result.features = features
    result.detected_feature_count = len(features)
    result.diagnostics = " / ".join(f"{name} {count}" for name, count in rejected.items())
    if match is None:
        result.failure_reason = "스터드 끝면 후보 3개 미만" if len(features) < 3 else "3차원 스터드 배열 검증 실패"
    else:
        center, rotation, ids, subset, measured, plane_rmse, rmse = match
        result.features = tuple(features[i] for i in ids)
        direct_points = np.array([feature.point for feature in result.features])
        edge_quality = [None] * len(ids)
        model = cfg.PATTERN[list(subset)]
        if settings.refine_cap_centers:
            refined = measured.copy()
            refined_direct = direct_points.copy()
            for i, feature in enumerate(result.features):
                refinement = refine_cap_center(feature, measured[i], rotation, depth, k, settings)
                if refinement is not None:
                    point, coverage, radial_std = refinement
                    refined[i] = refined_direct[i] = point
                    edge_quality[i] = (coverage, radial_std)
            refined_count = sum(edge is not None for edge in edge_quality)
            if refined_count:
                fit = rigid_fit(refined, model, rotation[:, 2])
                if fit is not None:
                    new_center, new_rotation, errors = fit
                    new_rmse = float(np.sqrt(np.mean(errors**2)))
                    if new_rmse <= settings.pattern_rmse_limit and np.max(errors) <= settings.chord_tolerance:
                        center, rotation, measured, rmse = new_center, new_rotation, refined, new_rmse
                        direct_points = refined_direct
                        result.refined_count = refined_count
                if not result.refined_count:
                    edge_quality = [None] * len(ids)
        if settings.weight_cap_fit:
            weights = cap_fit_weights(result.features, edge_quality, settings)
            if not np.allclose(weights, weights[0]):
                fit = rigid_fit(measured, model, rotation[:, 2], weights)
                if fit is not None:
                    new_center, new_rotation, errors = fit
                    new_rmse = float(np.sqrt(np.mean(errors**2)))
                    # The acceptance check still observes every point at full scale.
                    if new_rmse <= settings.pattern_rmse_limit and np.max(errors) <= settings.chord_tolerance:
                        center, rotation, rmse = new_center, new_rotation, new_rmse
                        result.weighted_fit = True
        result.measured_indices = subset
        result.detected_feature_count = len(ids)
        result.position_xyz = center
        result.orientation_quaternion = Rotation.from_matrix(rotation).as_quat()
        result.normal_vector = rotation[:, 2]
        result.pattern_rotation = pattern_angle(rotation)
        result.measured_feature_points = direct_points
        result.fitted_feature_points = cfg.PATTERN @ rotation.T + center
        # Use the measured chord lengths to estimate the observed PCD for full and partial patterns.
        chord = np.linalg.norm(measured[:, None] - measured, axis=2)
        model_chord = MODEL_DISTANCES[np.ix_(subset, subset)]
        pairs = np.triu_indices(len(ids), 1)
        result.pcd_diameter = float(cfg.PCD * np.mean(chord[pairs] / model_chord[pairs]))
        result.plane_rmse = plane_rmse
        result.pattern_rmse = rmse
        result.quality = "FULL" if len(ids) == cfg.COUNT else "PARTIAL"
        result.valid = True
    result.processing_time = perf_counter() - tic
    return result
