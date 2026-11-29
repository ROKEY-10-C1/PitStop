"""World conversion and symmetry-aware comparison, downstream from the estimator."""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

import config as cfg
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


def evaluate(result, points, outward):
    center, truth_rotation, order, *_ = fit_pattern(points, outward)
    truth = points[order]
    data = dict(center=center, rotation=truth_rotation, phase=pattern_angle(truth_rotation),
                quaternion=Rotation.from_matrix(truth_rotation).as_quat())
    if not result.valid:
        return data
    measured = result.measured_feature_points
    rolls = [np.roll(truth, i, axis=0) for i in range(cfg.COUNT)]
    aligned = min(rolls, key=lambda ordered: np.sum((measured - ordered)**2))
    axis = truth_rotation[:, 2]
    observed = Rotation.from_quat(result.orientation_quaternion).as_matrix()
    # Align the normals by the shortest rotation before computing twist.
    cross = np.cross(observed[:, 2], axis)
    sin = np.linalg.norm(cross)
    cos = np.clip(observed[:, 2] @ axis, -1., 1.)
    tilt = np.arctan2(sin, cos)
    x = observed[:, 0]
    if sin > 1e-9:
        x = Rotation.from_rotvec(tilt * cross / sin).apply(x)
    phase = np.degrees(np.arctan2(truth_rotation[:, 1] @ x, truth_rotation[:, 0] @ x))
    phase_error = abs((phase + cfg.PERIOD_DEG/2) % cfg.PERIOD_DEG - cfg.PERIOD_DEG/2)
    data.update(delta=result.position_xyz - center, tilt=np.degrees(tilt), phase_error=phase_error,
                measured=np.linalg.norm(measured - aligned, axis=1),
                fitted=np.linalg.norm(result.fitted_feature_points - aligned, axis=1))
    return data
