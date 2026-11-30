"""World conversion and symmetry-aware comparison, downstream from the estimator."""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

import vision_config as cfg
from pose_estimator import fit_pattern, pattern_angle


def to_world(result, rotation, translation):
    if not result.valid:
        return result
    world_rotation = rotation @ Rotation.from_quat(result.orientation_quaternion).as_matrix()
    return replace(result, frame_id=cfg.WORLD,
                   position_xyz=rotation @ result.position_xyz + translation,
                   orientation_quaternion=Rotation.from_matrix(world_rotation).as_quat(),
                   normal_vector=world_rotation[:, 2], pattern_rotation=pattern_angle(world_rotation),
                   measured_feature_points=result.measured_feature_points @ rotation.T + translation,
                   fitted_feature_points=result.fitted_feature_points @ rotation.T + translation)


def hub_position(result):
    rotation = Rotation.from_quat(result.orientation_quaternion)
    return result.position_xyz - rotation.apply(cfg.HUB_TO_STUD_CENTER)


def angular_errors(observed, reference):
    axis = reference[:, 2]
    cross = np.cross(observed[:, 2], axis)
    sin = np.linalg.norm(cross)
    cos = np.clip(observed[:, 2] @ axis, -1., 1.)
    tilt = np.arctan2(sin, cos)
    x = observed[:, 0]
    if sin > 1e-9:
        x = Rotation.from_rotvec(tilt * cross / sin).apply(x)
    phase = np.degrees(np.arctan2(reference[:, 1] @ x, reference[:, 0] @ x))
    phase_error = abs((phase + cfg.PERIOD_DEG/2) % cfg.PERIOD_DEG - cfg.PERIOD_DEG/2)
    return np.degrees(tilt), phase_error


def evaluate(result, points, outward, hub_truth=None):
    center, truth_rotation, order, *_ = fit_pattern(points, outward)
    truth = points[order]
    data = dict(center=center, rotation=truth_rotation, phase=pattern_angle(truth_rotation),
                quaternion=Rotation.from_matrix(truth_rotation).as_quat())
    if hub_truth is not None:
        data["hub_center"], data["hub_quaternion"] = hub_truth
    if not result.valid:
        return data
    measured = result.measured_feature_points
    measured_ids = list(result.measured_indices)
    rolls = [np.roll(truth, i, axis=0) for i in range(cfg.COUNT)]
    aligned = min(rolls, key=lambda ordered: np.sum((measured - ordered[measured_ids])**2))
    observed = Rotation.from_quat(result.orientation_quaternion).as_matrix()
    tilt, phase_error = angular_errors(observed, truth_rotation)
    fitted_radial = result.fitted_feature_points - result.position_xyz
    truth_radial = aligned - center
    entry_phase = np.degrees(np.arctan2(np.cross(fitted_radial, truth_radial) @ truth_rotation[:, 2],
                                       np.sum(fitted_radial * truth_radial, axis=1)))
    data.update(delta=result.position_xyz - center, tilt=tilt, phase_error=phase_error,
                max_entry_phase=float(np.max(np.abs(entry_phase))),
                measured=np.linalg.norm(measured - aligned[measured_ids], axis=1),
                fitted=np.linalg.norm(result.fitted_feature_points - aligned, axis=1))
    if hub_truth is not None:
        data["hub_delta"] = hub_position(result) - data["hub_center"]
        hub_rotation = Rotation.from_quat(data["hub_quaternion"]).as_matrix()
        data["hub_tilt"], data["hub_phase_error"] = angular_errors(observed, hub_rotation)
    return data
