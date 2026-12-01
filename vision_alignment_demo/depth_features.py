"""Depth surface extraction for the demo's wheel seats and inclined stud caps."""

from collections import Counter

import numpy as np
from scipy.spatial.transform import Rotation

from wheel_fasten_sim import config
from wheel_fasten_sim.pose_estimator import pattern_angle, plane, rays, select_pattern

from vision_alignment_demo import settings as cfg


def front_plane(depth, k, valid):
    """Vote for the plane with the largest support among nearby, locally smooth patches."""
    height, width = depth.shape
    # The working face is in the central field. The outer tire sidewall can
    # otherwise outvote it, and the near-field head fills the bottom of the view.
    top, bottom = height // 5, 4 * height // 5
    left, right = width // 4, 3 * width // 4
    roi = np.zeros_like(valid)
    roi[top:bottom, left:right] = valid[top:bottom, left:right]
    ys, xs = np.mgrid[top:bottom:12, left:right:12]
    ys, xs = ys.ravel(), xs.ravel()
    u = xs[:, None] + (0, -4, 4, 0, 0)
    v = ys[:, None] + (0, 0, 0, -4, 4)
    use = valid[v, u].all(axis=1)
    u, v = u[use], v[use]
    points = rays(np.column_stack((u.ravel(), v.ravel())), k).reshape(-1, 5, 3) * depth[v, u, None]
    normals = np.cross(points[:, 2] - points[:, 1], points[:, 4] - points[:, 3])
    lengths = np.linalg.norm(normals, axis=1)
    normals /= np.maximum(lengths[:, None], 1e-12)
    # Reject silhouettes and grazing surfaces before scoring plane hypotheses.
    errors = np.einsum("ijk,ik->ij", points - points[:, :1], normals)
    smooth = (np.max(np.abs(errors), axis=1) < .0003) & (np.abs(normals[:, 2]) > .40)
    normals, anchors = normals[smooth], points[smooth, 0]
    if not len(anchors):
        return None

    y, x = np.nonzero(roi[::6, ::6])
    y, x = 6*y, 6*x
    cloud = rays(np.column_stack((x, y)), k) * depth[y, x, None]
    offsets = np.einsum("ij,ij->i", anchors, normals)
    residual = np.abs(np.einsum("ij,kj->ik", normals, cloud) - offsets[:, None])
    support = residual < cfg.FACE_PLANE_TOLERANCE_M
    best = support[int(np.argmax(support.sum(axis=1)))]
    if np.count_nonzero(best) < 30:
        return None
    center, normal, _ = plane(cloud[best])
    return center, normal if center @ normal < 0 else -normal


def depth_range(depth):
    low, high = cfg.FACE_DEPTH_RANGE_M
    return np.isfinite(depth) & (depth >= low) & (depth <= high)


def plane_mask(depth, k, valid, center, normal, tolerance):
    height, width = depth.shape
    ray_x = normal[0] * (np.arange(width) - k[0, 2]) / k[0, 0]
    ray_y = normal[1] * (np.arange(height) - k[1, 2]) / k[1, 1]
    with np.errstate(invalid="ignore"):
        residual = depth * (ray_x + ray_y[:, None] + normal[2]) - center @ normal
    return (valid & (np.abs(residual) < tolerance)).astype(np.uint8) * 255


def fit_features(result, features, failure_reason):
    result.features = tuple(features)
    result.detected_feature_count = len(features)
    result.measured_feature_points = np.array([feature.point for feature in features]).reshape(-1, 3)
    match = select_pattern(features, config.DetectionSettings(), Counter(), minimum_count=config.COUNT)
    if match is None:
        result.failure_reason = failure_reason
        return result
    center, rotation, ids, subset, measured, plane_rmse, rmse = match
    result.position_xyz = center
    result.orientation_quaternion = Rotation.from_matrix(rotation).as_quat()
    result.normal_vector = rotation[:, 2]
    result.pattern_rotation = pattern_angle(rotation)
    result.features = tuple(features[i] for i in ids)
    result.measured_indices = subset
    result.measured_feature_points = measured
    result.fitted_feature_points = config.PATTERN @ rotation.T + center
    result.detected_feature_count = len(ids)
    result.plane_rmse = plane_rmse
    result.pattern_rmse = rmse
    result.quality = "FULL"
    result.valid = True
    return result
