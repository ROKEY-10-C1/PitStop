"""World conversion and symmetry-aware comparison, downstream from the estimator."""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from wheel_fasten_sim import config as cfg
from wheel_fasten_sim.pose_estimator import pattern_angle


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
