"""Shared model conventions and ROS names. Distances are in metres."""

from dataclasses import dataclass
from enum import Enum

import numpy as np

DEFAULT_OBSERVATION_DISTANCE = .26
WORLD = "world"
OPTICAL = "fasten_wrist_optical"
VISION_CORNER = "FL"
VISION_SPINDLE_RPM = 960.
VISION_SPINDLE_DECEL_GAIN = 4800.
CAMERA_HEIGHT_M = .20
OBSERVATION_TOOL_STAND_OFF_M = .18
VISION_RESOLUTION = (960, 720)
MAX_OBSERVATION_FRAMES = 5
MAX_OBSERVATION_RETRIES = 2
OBSERVATION_CENTER_MIN_FRAMES = 2
OBSERVATION_CENTER_MAX_SPREAD_M = .002
OBSERVATION_CENTER_MAX_FIT_RMSE_M = .001
OBSERVATION_CENTER_MAX_TILT_DEG = 15.
OBSERVATION_CENTER_DEPTH_TOLERANCE_M = .045
OBSERVATION_MIN_SHIFT_M = .0005
OBSERVATION_MAX_SHIFT_M = .012
OBSERVATION_POSITION_TOLERANCE_M = .001
MIN_AGREEING_FRAMES = 3
RENDER_SUBFRAMES = 12
MONITOR_FRAME_TOPIC = "/vision/fasten/frame"
MONITOR_STATE_TOPIC = "/vision/fasten/state"
MONITOR_FRAME_FORMAT = "cn7 rgbd npz"
GUI_RENDER_INTERVAL = 1 / 30
PCD = .1143
FACE_DIAMETER = .0094  # render tip-cap diameter
SEAT_MOUTH_DIAMETER = .0224
HUB_TO_STUD_CENTER = (0., 0., .076)  # Hub Prim coordinates, not projection from the mating face
COUNT = 5
PERIOD_DEG = 360 / COUNT
ANGLES = np.arange(COUNT) * 2 * np.pi / COUNT
PATTERN = PCD / 2 * np.column_stack((np.cos(ANGLES), np.sin(ANGLES), np.zeros(COUNT)))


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
    depth_cap_relief: float = .0025
    tracking_ttl_s: float = 1.0
    tracking_margin_px: int = 12
    tracking_fast_distance: float = .008
    tracking_match_distance: float = .025
    common_plane_limit: float = .0015
    recovery_search_radius_m: float = .011
    recovery_plane_band_m: float = .0012
    recovery_center_limit_m: float = .003
    refine_cap_centers: bool = True
    weight_cap_fit: bool = True
    cap_weight_floor: float = .35
    cap_edge_step_m: float = .0008
    circle_radius_tolerance_m: float = .001
    circle_residual_limit_m: float = .00045
    circle_max_shift_m: float = .0015


@dataclass(frozen=True)
class Settings:
    stand_off: float = .10
    control_period: float = 1 / 30
    entry_error: float = .0007
    axis_error_deg: float = .5
    pattern_error_deg: float = .5
    seat_error: float = .0007
    turn_error: float = .15
    wheel_gap: float = .0065
    wheel_tilt_deg: float = 2.7
    stud_protrusion: float = .003
    spindle_deg_s: float = 240. * 6.
    spindle_decel_gain: float = 1800.
    spindle_stop_turns: float = .025
    feed_lateral_error: float = .001
    motion_timeout: float = 20.
    phase_timeout: float = 6.
    reload_rise_m: float = .12


def monitor_qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)
