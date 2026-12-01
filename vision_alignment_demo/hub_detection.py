"""Use the shared stud estimator, with a depth fallback for the inclined D455 view."""

from collections import Counter
from time import perf_counter

import cv2

from cn7_common.cell.fitment import STUD_PROJECTION
from wheel_fasten_sim import config
from wheel_fasten_sim.pose_estimator import PoseResult, ellipse_candidates, estimate, sample_candidates

from vision_alignment_demo import settings as cfg
from vision_alignment_demo.depth_features import depth_range, fit_features, front_plane, plane_mask

DETECTION = config.DetectionSettings()


def estimate_hub(rgb, depth, k, timestamp, predicted):
    started = perf_counter()
    result = estimate(config.ObservationMode.FASTEN, rgb, depth, k, timestamp, predicted=predicted)
    if result.quality == "FULL":
        return result

    valid = depth_range(depth)
    surface = front_plane(depth, k, valid)
    if surface is None:
        return result
    face, outward = surface
    # The visible flange and the stud end faces share a normal. Use their
    # model spacing to find cap pixels, then lift each cap with its measured depth.
    mask = plane_mask(depth, k, valid, face + outward * STUD_PROJECTION, outward, cfg.STUD_PLANE_TOLERANCE_M)
    ellipses = ellipse_candidates(mask, k, DETECTION, config.FACE_DIAMETER)
    features = sample_candidates([(ellipse, None) for ellipse in ellipses], depth, k, DETECTION, Counter())
    fallback = fit_features(PoseResult(config.ObservationMode.FASTEN, timestamp, config.OPTICAL), features,
                            "Five stud caps did not match the 114.3 mm PCD")
    if not fallback.valid:
        return result
    fallback.processing_time = perf_counter() - started
    return fallback
