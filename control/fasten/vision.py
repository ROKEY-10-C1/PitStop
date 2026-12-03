"""RGB-D observation consensus and socket error measurements — 순수 계산(비전 노드도 import).
Isaac 쪽 촬영·발행은 isaac/cell_runtime/fasten/vision_capture.py."""

from itertools import combinations

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from control.fasten import config
from control.fasten.vision_geometry import angular_errors, to_world
from control.fasten.pose_estimator import project, rigid_fit

def match_studs(points, reference):
    # The detector orders the five studs cyclically, with an arbitrary first stud.
    return min((np.roll(points, shift, axis=0) for shift in range(config.COUNT)),
               key=lambda candidate: np.max(np.linalg.norm(candidate - reference, axis=1)))


def observation_consensus(samples, settings, pose_type=None):
    """pose_type: 허브 자세를 담을 (xyz, rotation) 형. 없으면 fastening.Pose(pxr 필요). 비전 노드는 같은 모양의 형을 넘긴다."""
    Pose = pose_type
    if Pose is None:
        from cell_runtime.fasten.fastening import Pose

    limits = (settings.entry_error, settings.axis_error_deg, settings.pattern_error_deg)
    diagnostic = {
        "full_frames": len(samples),
        "required_frames": config.MIN_AGREEING_FRAMES,
        "limits": [1000 * limits[0], *limits[1:]],
        "reason": "FULL 프레임 부족",
    }
    agreed = []
    closest = float("inf")
    for group in combinations(samples, config.MIN_AGREEING_FRAMES):
        spread = axis = phase = 0.
        for (_, points_a, rotation_a), (_, points_b, rotation_b) in combinations(group, 2):
            spread = max(spread, float(np.max(np.linalg.norm(match_studs(points_b, points_a) - points_a, axis=1))))
            tilt, twist = angular_errors(rotation_a, rotation_b)
            axis, phase = max(axis, float(tilt)), max(phase, float(twist))
        ratios = [value / max(limit, np.finfo(float).eps) for value, limit in zip((spread, axis, phase), limits)]
        exceeded = [name for name, value, limit in
                    zip(("위치", "축", "위상"), (spread, axis, phase), limits) if value > limit]
        if max(ratios) < closest:
            closest = max(ratios)
            diagnostic.update(
                compared_frames=[index for index, _, _ in group],
                max_spread_mm=1000 * spread, max_axis_difference_deg=axis, max_phase_difference_deg=phase,
                reason=("허용 초과 · " + ", ".join(exceeded)) if exceeded else "최종 PCD 정합 실패",
            )
        if not exceeded:
            agreed.append((spread, axis, phase, group))

    for spread, axis, phase, group in sorted(agreed, key=lambda item: item[:3]):
        reference, normal = group[0][1], group[0][2][:, 2]
        median = np.median([match_studs(points, reference) for _, points, _ in group], axis=0)
        fit = rigid_fit(median, config.PATTERN, normal)
        if fit is None:
            continue
        center, rotation, _ = fit
        tips = config.PATTERN @ rotation.T + center
        hub = Pose(center - rotation @ config.HUB_TO_STUD_CENTER, rotation)
        return (hub, tips), {
            **diagnostic, "reason": "합의 통과",
            "compared_frames": [index for index, _, _ in group],
            "used_frames": [index for index, _, _ in group],
            "max_spread_mm": 1000 * spread,
            "max_axis_difference_deg": axis,
            "max_phase_difference_deg": phase,
        }
    return None, diagnostic


def detection_diagnostics(optical, optical_rotation, lens, intrinsics, reference):
    """Read-only evidence for the monitor, independent of target selection."""
    report = {
        "detected": optical.detected_feature_count,
        "failure_reason": optical.failure_reason,
        "diagnostics": optical.diagnostics,
        "processing_ms": optical.processing_time * 1000.,
        "overlays": [{"ellipse": [list(map(float, feature.ellipse[0])),
                                  list(map(float, feature.ellipse[1])), float(feature.ellipse[2])],
                      "box": list(map(int, feature.search_box)) if feature.search_box is not None else None}
                     for feature in optical.features],
    }
    if reference is not None:
        report["reference_px"] = project((reference.tips - lens) @ optical_rotation, intrinsics).tolist()
    if not optical.valid:
        return report
    world = to_world(optical, optical_rotation, lens)
    estimated_rotation = Rotation.from_quat(world.orientation_quaternion)
    hub_xyz = world.position_xyz - estimated_rotation.apply(config.HUB_TO_STUD_CENTER)
    indices = list(map(int, optical.measured_indices))
    report.update(
        hub_xyz_m=hub_xyz.tolist(), quaternion_xyzw=world.orientation_quaternion.tolist(),
        phase_deg=float(world.pattern_rotation), pcd_mm=float(1000 * optical.pcd_diameter),
        plane_rmse_mm=float(1000 * optical.plane_rmse),
        pattern_rmse_mm=float(1000 * optical.pattern_rmse),
        measured_indices=indices,
        measured_fit_mm=(1000 * np.linalg.norm(
            optical.measured_feature_points - optical.fitted_feature_points[indices], axis=1)).tolist(),
    )
    if reference is not None:
        _, assignment = linear_sum_assignment(np.linalg.norm(
            world.fitted_feature_points[:, None] - reference.tips[None, :], axis=2))
        tips = reference.tips[assignment]
        tilt, phase = angular_errors(estimated_rotation.as_matrix(), reference.hub.rotation)
        report.update(
            reference_hub_xyz_m=reference.hub.xyz.tolist(),
            reference_measured_mm=(1000 * np.linalg.norm(world.measured_feature_points - tips[indices], axis=1)).tolist(),
            reference_fitted_mm=(1000 * np.linalg.norm(world.fitted_feature_points - tips, axis=1)).tolist(),
            reference_hub_error_mm=(1000 * (hub_xyz - reference.hub.xyz)).tolist(),
            reference_axis_deg=float(tilt), reference_phase_deg=float(phase),
        )
    return report


def reliable_hub_center(result):
    """Recover the hub center in optical coordinates for observation motion only."""
    if (not result.valid or result.detected_feature_count < 3
            or not 0 <= result.pattern_rmse <= config.OBSERVATION_CENTER_MAX_FIT_RMSE_M
            or not 0 <= result.plane_rmse <= config.DetectionSettings().cap_plane_rmse_limit
            or -result.normal_vector[2] < np.cos(np.deg2rad(config.OBSERVATION_CENTER_MAX_TILT_DEG))):
        return None
    center = result.position_xyz - Rotation.from_quat(result.orientation_quaternion).apply(
        config.HUB_TO_STUD_CENTER)
    expected_depth = config.DEFAULT_OBSERVATION_DISTANCE + config.HUB_TO_STUD_CENTER[2]
    if (np.all(np.isfinite(center))
            and abs(center[2] - expected_depth) <= config.OBSERVATION_CENTER_DEPTH_TOLERANCE_M):
        return center
    return None


def observation_center(centers, intrinsics, optical_rotation):
    if len(centers) < config.OBSERVATION_CENTER_MIN_FRAMES:
        return None
    spread = max(np.linalg.norm(a - b) for a, b in combinations(centers, 2))
    if spread > config.OBSERVATION_CENTER_MAX_SPREAD_M:
        return None
    center = np.median(centers, axis=0)
    error_px = project(center[None, :], intrinsics)[0] - intrinsics[:2, 2]
    return {
        "center_error_px": error_px.tolist(),
        "world_shift_m": (optical_rotation[:, :2] @ center[:2]).tolist(),
        "center_frames": len(centers),
        "center_spread_mm": float(1000 * spread),
    }
