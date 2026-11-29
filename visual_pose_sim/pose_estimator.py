"""FASTEN_MODE geometry. This module only receives camera observations and calibration."""

from dataclasses import dataclass
from itertools import combinations
from time import perf_counter

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

import config as cfg


@dataclass
class Feature:
    ellipse: tuple
    point: np.ndarray
    roi: np.ndarray
    plane_rmse: float


@dataclass
class PoseResult:
    observation_mode: cfg.ObservationMode
    timestamp: int
    frame_id: str
    object_id: str = cfg.OBJECT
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


def sample_cap(ellipse, depth, k, settings):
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
        return None
    pixels = np.column_stack((xx[mask], yy[mask]))
    xyz = rays(pixels, k) * z[mask, None]
    center, normal, residual = plane(xyz)
    keep = np.abs(residual) <= settings.cap_plane_rmse_limit
    if keep.sum() < max(6, .8 * len(xyz)):
        return None
    center, normal, residual = plane(xyz[keep])
    ray = rays(np.array([[u, v]]), k)[0]
    denom = normal @ ray
    if abs(denom) < .3:
        return None
    distance = (normal @ center) / denom
    major = np.array([c, s]) * a if a >= b else np.array([-s, c]) * b
    # Intersect both major-axis endpoints with the sampled plane for a metric diameter.
    ends = rays(np.array([u, v]) + np.array([-.5, .5])[:, None] * major, k)
    cosines = ends @ normal
    if np.any(np.abs(cosines) < .2):
        return None
    diameter = np.linalg.norm(np.diff(ends * ((center @ normal) / cosines)[:, None], axis=0))
    if abs(diameter - cfg.FACE_DIAMETER) > settings.diameter_tolerance:
        return None
    rmse = float(np.sqrt(np.mean(residual**2)))
    if rmse > settings.cap_plane_rmse_limit or not settings.minimum_depth <= distance <= settings.maximum_depth:
        return None
    return Feature(ellipse, distance * ray, pixels[keep], rmse)


def rgb_edges(rgb):
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    lo, hi = np.percentile(gray[::4, ::4], (15, 95))
    contrast = max(25., hi - lo)
    return cv2.Canny(gray, .19 * contrast, .45 * contrast)


def depth_cap_regions(depth, settings):
    # A stud tip sits closer than the surface surrounding its opening. Closing
    # fills those small depressions in the depth image without using the GT projection.
    valid = np.isfinite(depth) & (depth >= settings.minimum_depth) & (depth <= settings.maximum_depth)
    surface = np.where(valid, depth, settings.maximum_depth).astype(np.float32, copy=False)
    size = settings.depth_neighborhood_px
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))
    background = cv2.morphologyEx(surface, cv2.MORPH_CLOSE, kernel)
    return (valid & (background - surface >= settings.depth_cap_relief)).astype(np.uint8)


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


def sample_candidates(ellipses, depth, k, settings):
    features = []
    for ellipse in ellipses[:settings.max_candidates * 4]:
        if any(np.linalg.norm(np.subtract(ellipse[0], f.ellipse[0])) < 2. for f in features):
            continue
        feature = sample_cap(ellipse, depth, k, settings)
        if feature is not None:
            features.append(feature)
        if len(features) == settings.max_candidates:
            break
    return tuple(features)


def cap_from_opening(ellipse, depth, k, settings):
    """Use an RGB opening to bound a local search for the nearer depth surface."""
    (u, v), axes, angle = ellipse
    radius = int(np.ceil(max(axes) / 2)) + 1
    x0, y0 = max(0, int(u)-radius), max(0, int(v)-radius)
    patch = depth[y0:int(v)+radius+1, x0:int(u)+radius+1]
    if patch.size == 0:
        return None
    inside = np.zeros(patch.shape, np.uint8)
    cv2.ellipse(inside, ((u-x0, v-y0), axes, angle), 1, -1)
    valid = (inside != 0) & np.isfinite(patch) & (patch >= settings.minimum_depth) & (patch <= settings.maximum_depth)
    if np.count_nonzero(valid) < 12:
        return None
    nearest = float(np.percentile(patch[valid], 15))
    opening = max(axes) * nearest / min(k[0, 0], k[1, 1])
    if not cfg.FACE_DIAMETER <= opening <= cfg.SEAT_MOUTH_DIAMETER + settings.diameter_tolerance:
        return None
    band = settings.depth_cap_relief
    front = (valid & (patch >= nearest - band) & (patch <= nearest + band)).astype(np.uint8)
    contours, _ = cv2.findContours(front, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return None
    cap = max(contours, key=cv2.contourArea)
    if len(cap) < 8:
        return None
    (x, y), cap_axes, cap_angle = cv2.fitEllipse(cap)
    if min(cap_axes) < settings.minimum_minor_axis_px or min(cap_axes) / max(cap_axes) < .4:
        return None
    if np.hypot(x+x0-u, y+y0-v) > .35 * min(axes):
        return None
    return ((x+x0, y+y0), cap_axes, cap_angle)


def fit_pattern(points, outward_hint):
    center, normal, residual = plane(points)
    if normal @ outward_hint < 0:
        normal = -normal
    radial = points - center
    x = radial[0] - (radial[0] @ normal) * normal
    x /= np.linalg.norm(x)
    y = np.cross(normal, x)
    order = np.argsort(np.mod(np.arctan2(radial @ y, radial @ x) + 1e-8, 2*np.pi))
    u, _, vt = np.linalg.svd(cfg.PATTERN.T @ radial[order])
    rotation = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
    fitted = cfg.PATTERN @ rotation.T + center
    pattern_rmse = np.sqrt(np.mean(np.sum((fitted - points[order])**2, axis=1)))
    basis = np.column_stack((x, y))
    xy = radial @ basis
    circle = np.linalg.lstsq(np.column_stack((2 * xy, np.ones(len(points)))),
                             np.sum(xy**2, axis=1), rcond=None)[0]
    diameter = 2 * np.sqrt(max(0., circle[2] + circle[:2] @ circle[:2]))
    return center, rotation, order, fitted, float(diameter), float(np.sqrt(np.mean(residual**2))), float(pattern_rmse)


def select_pattern(features, settings):
    if len(features) < cfg.COUNT:
        return None
    points = np.array([f.point for f in features])
    distances = np.linalg.norm(points[:, None] - points, axis=2)
    chords = np.linalg.norm(cfg.PATTERN[[1, 2]] - cfg.PATTERN[0], axis=1)
    adjacent = np.min(abs(distances[..., None] - chords), axis=2) <= settings.chord_tolerance
    best = None
    for i, neighbors in enumerate(adjacent):
        for rest in combinations(np.flatnonzero(neighbors[i+1:]) + i + 1, cfg.COUNT - 1):
            if not all(adjacent[a, b] for a, b in combinations(rest, 2)):
                continue
            indices = np.array((i, *rest))
            sample = points[indices]
            fit = fit_pattern(sample, -sample.mean(axis=0))
            error = fit[-1]
            if error <= settings.pattern_rmse_limit and (best is None or error < best[0][-1]):
                best = fit, indices
    return best


def pattern_angle(rotation):
    """Azimuth modulo 72 degrees in the plane, from projected +X (or +Y near poles)."""
    normal = rotation[:, 2]
    anchor = np.eye(3)[int(abs(normal[0]) > .95)]
    x = anchor - (anchor @ normal) * normal
    x /= np.linalg.norm(x)
    y = np.cross(normal, x)
    return float(np.degrees(np.arctan2(y @ rotation[:, 0], x @ rotation[:, 0])) % cfg.PERIOD_DEG)


def estimate(mode, rgb, depth, k, timestamp, settings=cfg.DetectionSettings()):
    tic = perf_counter()
    result = PoseResult(mode, timestamp, cfg.OPTICAL)
    if mode != cfg.ObservationMode.FASTEN:
        result.failure_reason = f"{mode.value} unsupported"
    else:
        rgb_ellipses = ellipse_candidates(rgb_edges(rgb), k, settings, cfg.SEAT_MOUTH_DIAMETER)
        rgb_features = sample_candidates(rgb_ellipses, depth, k, settings)
        result.features = rgb_features
        match = select_pattern(rgb_features, settings)
        depth_count = 0
        if match is None:
            depth_ellipses = ellipse_candidates(depth_cap_regions(depth, settings), k, settings,
                                                cfg.FACE_DIAMETER + settings.diameter_tolerance)
            refined = [cap for ellipse in rgb_ellipses[:settings.max_candidates * 4]
                       if (cap := cap_from_opening(ellipse, depth, k, settings)) is not None]
            depth_features = sample_candidates(refined + depth_ellipses, depth, k, settings)
            depth_count = len(depth_features)
            result.features = depth_features
            match = select_pattern(result.features, settings)
            if match is None:
                result.features += tuple(
                    feature for feature in rgb_features
                    if all(np.linalg.norm(feature.point - depth_feature.point) >= .002
                           for depth_feature in depth_features)
                )
                match = select_pattern(result.features, settings)
        result.detected_feature_count = len(result.features)
        if match is None:
            reason = "Fewer than five cap candidates" if len(result.features) < cfg.COUNT else "No valid 3D stud pattern"
            result.failure_reason = f"{reason} (RGB {len(rgb_features)}, Depth {depth_count})"
        else:
            (center, rotation, order, fitted, diameter, plane_rmse, pattern_rmse), indices = match
            result.features = tuple(result.features[i] for i in indices[order])
            result.detected_feature_count = len(result.features)
            result.position_xyz = center
            result.orientation_quaternion = Rotation.from_matrix(rotation).as_quat()
            result.normal_vector = rotation[:, 2]
            result.pattern_rotation = pattern_angle(rotation)
            result.measured_feature_points = np.array([item.point for item in result.features])
            result.fitted_feature_points = fitted
            result.pcd_diameter = diameter
            result.plane_rmse = plane_rmse
            result.pattern_rmse = pattern_rmse
            result.valid = True
    result.processing_time = perf_counter() - tic
    return result
