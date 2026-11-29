"""Shared model conventions and ROS names. Distances are in metres."""

from dataclasses import dataclass
from enum import Enum

import numpy as np

CAMERA = "/World/LeftFastenRobot/link_6/WristD455Mount/D455/ColorOptics"
ROBOT = "/World/LeftFastenRobot"
# RS080N observation pose for the authored FL wheel location. Degrees in joint_1–6 order.
START_JOINT_DEG = (-58.31861, 36.03237, -82.38145, -99.73275, -59.03042, -60.79824)
OPTICAL = "cn7_left_wrist_d455_optical"
WORLD = "world"
OBJECT = "FL"
ROOT = "/World/Live/FL"
PREFIX = "/vision"
RGB = PREFIX + "/camera/rgb"
DEPTH = PREFIX + "/camera/depth"
INFO = PREFIX + "/camera/camera_info"
TRUTH = PREFIX + "/ground_truth_features"
PCD = .1143
FACE_DIAMETER = .0094  # checked against the tip-cap mesh on startup
COUNT = 5
PERIOD_DEG = 360 / COUNT
ANGLES = np.arange(COUNT) * 2 * np.pi / COUNT
PATTERN = PCD / 2 * np.column_stack((np.cos(ANGLES), np.sin(ANGLES), np.zeros(COUNT)))
DEFAULT_HZ = 5.
RESOLUTION = (640, 480)
VIEWPORT_HZ = 15.


class ObservationMode(str, Enum):
    HUB = "HUB_MODE"
    WHEEL = "WHEEL_MODE"
    FASTEN = "FASTEN_MODE"


REFERENCE = {
    ObservationMode.HUB: "hub_mating_face_center",
    ObservationMode.WHEEL: "wheel_rear_mating_face_center",
    ObservationMode.FASTEN: "stud_tip_pattern_center",
}


@dataclass(frozen=True)
class DetectionSettings:
    minimum_depth: float = .08
    maximum_depth: float = 1.5
    minimum_minor_axis_px: float = 4.
    diameter_tolerance: float = .003
    chord_tolerance: float = .003
    pattern_rmse_limit: float = .002
    cap_plane_rmse_limit: float = .001
    roi_fraction: float = .62
    max_candidates: int = 36


def image_qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE)
