"""RGB-D observation consensus and socket error measurements."""

from copy import copy
from itertools import combinations

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from wheel_fasten_sim import config
from wheel_fasten_sim.pose_estimator import project, rigid_fit
from wheel_fasten_sim.vision_geometry import angular_errors


def match_studs(points, reference):
    # The detector orders the five studs cyclically, with an arbitrary first stud.
    return min((np.roll(points, shift, axis=0) for shift in range(config.COUNT)),
               key=lambda candidate: np.max(np.linalg.norm(candidate - reference, axis=1)))


def observation_consensus(samples, settings, pose_type=None):
    """pose_type: 허브 자세를 담을 (xyz, rotation) 형. 없으면 fastening.Pose(pxr 필요). 비전 노드는 같은 모양의 형을 넘긴다."""
    Pose = pose_type
    if Pose is None:
        from fastening import Pose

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


def start_fastening(controller, target):
    from fastening import FastenController

    controller.task.vision_target = target
    obs = controller.task.observe()
    controller.wheel_ready(obs)
    for nut, rotor, offset in zip(obs.nuts, obs.rotors, controller.task.hold_offsets):
        if np.linalg.norm(nut.xyz - rotor.point(offset)) > controller.config.entry_error:
            raise RuntimeError("Loaded nut pose does not match its retention")
    planner = copy(controller)
    planner.metrics = {}
    candidates = []
    for index in range(config.COUNT):
        FastenController.target_rotation(planner, obs, symmetry_index=index)
        tips = obs.tips[planner.mapping] + obs.hub.rotation[:, 2] * controller.config.stand_off
        position, rotation = planner.flange_goal(obs, tips)
        turn = Rotation.from_matrix(obs.flange.rotation.T @ rotation).magnitude()
        candidates.append((turn, index, position, rotation))
    for turn, index, position, rotation in sorted(candidates, key=lambda item: item[0]):
        try:
            goal = controller.solve(obs, position, rotation)
            motion = controller.plan_motion(obs, goal, allow_detour=False)
        except (RuntimeError, ValueError):
            continue
        FastenController.target_rotation(controller, obs, symmetry_index=index)
        controller.queue_motion(motion)
        controller.enter("APPROACH")
        return float(np.degrees(turn))
    raise RuntimeError("No reachable direct approach among the five RGB-D fastening phases")


def score(task, kind):
    """Diagnose each nut in socket order at the current physics step, in millimetres."""
    obs = task.observe(truth=True)
    outward = obs.hub.rotation[:, 2]
    tips = obs.tips if kind == "entry" else obs.seats
    sockets = np.array([nut.xyz for nut in obs.nuts])
    distances = np.linalg.norm(sockets[:, None] - tips[None, :], axis=2)
    _, indices = linear_sum_assignment(distances)
    tips = tips[indices]
    a, b = sockets - sockets.mean(axis=0), tips - tips.mean(axis=0)
    phase = np.degrees(np.arctan2(np.cross(a, b) @ outward, np.sum(a * b, axis=1)))
    metrics = {
        **_nut_position_metrics(sockets - tips, outward),
        "axis_deg": float(np.degrees(np.arccos(np.clip(-obs.tcp.rotation[:, 2] @ outward, -1., 1.)))),
        "max_phase_deg": float(np.max(np.abs(phase))),
    }
    if task.vision_target is not None:
        measured = task.observe()
        vision_positions = measured.tips if kind == "entry" else measured.seats
        distances = np.linalg.norm(sockets[:, None] - vision_positions[None, :], axis=2)
        _, vision_indices = linear_sum_assignment(distances)
        metrics.update({f"vision_{name}": value for name, value in
                        _nut_position_metrics(sockets - vision_positions[vision_indices],
                                              measured.hub.rotation[:, 2]).items()})
    return metrics


def _nut_position_metrics(delta, outward):
    axial = 1000 * (delta @ outward)
    lateral = np.linalg.norm(1000 * delta - axial[:, None] * outward, axis=1)
    metrics = {
        "max_position_mm": float(np.max(np.hypot(axial, lateral))),
        "max_axial_mm": float(np.max(np.abs(axial))),
        "max_lateral_mm": float(np.max(lateral)),
    }
    for i, (along, across) in enumerate(zip(axial, lateral), start=1):
        metrics[f"nut_{i}_axial_mm"] = float(along)
        metrics[f"nut_{i}_lateral_mm"] = float(across)
    return metrics
