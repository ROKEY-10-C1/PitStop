"""Recover the five lug-seat centers from recesses in the observed wheel face."""

from time import perf_counter

import cv2
import numpy as np

from cn7_common.cell.fitment import SEAT_MOUTH
from wheel_fasten_sim import config
from wheel_fasten_sim.pose_estimator import Feature, PoseResult, rays

from vision_alignment_demo import settings as cfg
from vision_alignment_demo.depth_features import depth_range, fit_features, front_plane, plane_mask


def hole_features(depth, k, valid, center, normal):
    mask = plane_mask(depth, k, valid, center, normal, cfg.FACE_PLANE_TOLERANCE_M)
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    if hierarchy is None:
        return []

    tangent = np.cross(normal, [0., 1., 0.])
    tangent /= np.linalg.norm(tangent)
    basis = np.column_stack((tangent, np.cross(normal, tangent)))
    features = []
    for contour, links in zip(contours, hierarchy[0]):
        if links[3] == -1 or len(contour) < 16:
            continue
        pixels = contour[:, 0]
        directions = rays(pixels, k)
        denominators = np.einsum("ij,j->i", directions, normal)
        if np.any(np.abs(denominators) < .1):
            continue
        rim = directions * ((center @ normal) / denominators)[:, None]
        local = (rim - center) @ basis
        origin = local.mean(axis=0)
        xy = local - origin
        if np.any(np.ptp(xy, axis=0) > SEAT_MOUTH + 2 * cfg.WHEEL_RADIUS_TOLERANCE_M):
            continue
        design = np.column_stack((2 * xy, np.ones(len(xy))))
        circle, *_ = np.linalg.lstsq(design, np.sum(xy**2, axis=1), rcond=None)
        radii = np.linalg.norm(xy - circle[:2], axis=1)
        radius = radii.mean()
        if abs(radius - SEAT_MOUTH/2) > cfg.WHEEL_RADIUS_TOLERANCE_M or radii.std() > cfg.WHEEL_CIRCLE_RMSE_M:
            continue
        point = center + basis @ (origin + circle[:2])
        features.append(Feature(cv2.fitEllipse(contour), point, pixels, 0., rim))
    return features


def estimate_wheel(depth, k, timestamp):
    started = perf_counter()
    result = PoseResult(config.ObservationMode.WHEEL, timestamp, config.OPTICAL)
    valid = depth_range(depth)
    surface = front_plane(depth, k, valid)
    if surface is None:
        result.failure_reason = "Wheel face plane unavailable"
        return result
    features = hole_features(depth, k, valid, *surface)
    result = fit_features(result, features, "Five wheel seats did not match the 114.3 mm PCD")
    result.processing_time = perf_counter() - started
    return result
