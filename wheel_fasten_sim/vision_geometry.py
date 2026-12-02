"""World conversion and symmetry-aware comparison, downstream from the estimator."""

from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation

from wheel_fasten_sim import config as cfg
from wheel_fasten_sim.pose_estimator import pattern_angle


def camera_intrinsics(width, height, focal_length, horizontal_aperture):
    """Pinhole K of a square-pixel Isaac Sim render in the OpenCV pixel-center convention.

    OpenCV puts pixel centers on integer coordinates, so the optical center of a W x H image
    is ((W-1)/2, (H-1)/2). W/2 shifts every ray by 0.5 px: on the 960 x 720 D455 at 260 mm it
    biased the stud center by -0.23/-0.23 mm (standard hub path, 2026-12-02; the D405 mount
    camera measured -0.34/-0.34 mm at 0.3 m on 2026-11-30).
    """
    f = width * focal_length / horizontal_aperture
    return np.array([[f, 0., (width - 1) / 2], [0., f, (height - 1) / 2], [0., 0., 1.]])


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
