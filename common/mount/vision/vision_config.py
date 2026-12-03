"""Shared model conventions and ROS names. Distances are in metres."""

from dataclasses import dataclass
from enum import Enum

import numpy as np

CAMERA = "/World/LeftFastenRobot/link_6/WristD455Mount/D455/ColorOptics"
ROBOT = "/World/LeftFastenRobot"
# Lens-to-stud-center distance in metres, with RS080N joint_1–6 angles in degrees.
OBSERVATION_JOINT_DEG = {
    0.26: (-50.25191, 47.98902, -65.91373, -102.52281, -51.62335, -63.71938),
    0.19: (-48.66953, 50.64298, -61.02063, -99.11379, -48.92799, -67.76998),
}
DEFAULT_OBSERVATION_DISTANCE = 0.26
OPTICAL = "cn7_left_wrist_d455_optical"
WORLD = "world"
OBJECT = "FL"
ROOT = "/World/Live/FL"
PREFIX = "/vision"
RGB = PREFIX + "/camera/rgb"
DEPTH = PREFIX + "/camera/depth"
COMPRESSED_DEPTH = DEPTH + "/compressed"
DEPTH_FORMAT = "32FC1; zlib little-endian"
INFO = PREFIX + "/camera/camera_info"
TRUTH = PREFIX + "/ground_truth_features"
PCD = .1143
FACE_DIAMETER = .0094  # checked against the tip-cap mesh on startup
SEAT_MOUTH_DIAMETER = .0224
HUB_TO_STUD_CENTER = (0., 0., .076)  # Hub Prim coordinates, not projection from the mating face
# Vision evaluation limits mirror cell_runtime.fasten.fastening.Settings for ALIGN/ENGAGE.
FASTEN_ENTRY_ERROR_M = .0007
FASTEN_AXIS_ERROR_DEG = .5
FASTEN_PATTERN_ERROR_DEG = .5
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
    depth_cap_relief: float = .0025
    tracking_ttl_s: float = 1.0
    tracking_margin_px: int = 12
    tracking_fast_distance: float = .008
    tracking_match_distance: float = .025
    common_plane_limit: float = .0015
    refine_cap_centers: bool = True
    weight_cap_fit: bool = True
    cap_weight_floor: float = .35
    cap_edge_step_m: float = .0008
    circle_radius_tolerance_m: float = .001
    circle_residual_limit_m: float = .00045
    circle_max_shift_m: float = .0015


def image_qos():
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.VOLATILE)


# ---- WHEEL_MODE (장착 로봇, 2026-11-30): 벨트 위에 바깥면을 위로 누운 타이어를 위 카메라로 본다 ----
# 기하는 시뮬레이션 휠(isaac/cell_runtime/mount/params.py, visual_pose_sim README의 조합 USD 확인값)과 같다.
LUG_HOLE_DIAMETER = .0134          # 체결 구멍(너트 시트 목 아래로 관통)
CENTRE_BORE = .0671
WHEEL_WEB_FRONT_Z = .060           # 휠 로컬: 웹 앞면(바깥, 위를 향함) / 너트 시트 목 / 후면 결합면
WHEEL_SEAT_NECK_Z = .052
WHEEL_REAR_FACE_Z = .046
# 장착 셀의 휠 몸체 원점도 위 Z값과 같은 프레임이다(2026-11-30 첫 렌더 측정: 후면 결합면 가정(14 mm)이면 원점이 46 mm 높게
# 나왔다). wheel_mode.wheel_origin이 쓴다
WHEEL_FACE_TO_ORIGIN = WHEEL_WEB_FRONT_Z   # 장착 셀 휠 몸체 원점에서 웹 앞면까지(첫 렌더 측정: 앞면 = 원점 +60 mm)


@dataclass(frozen=True)
class WheelSettings:
    minimum_depth: float = .15
    maximum_depth: float = 2.0
    hole_relief: float = .004          # 웹 앞면보다 이만큼 깊으면 구멍(너트 시트·관통) 후보
    diameter_low: float = .010         # 후보 지름 범위(시트 입구 22.4 ~ 관통 13.4 사이를 넉넉히)
    diameter_high: float = .028
    roundness: float = .6              # 타원 단축/장축 하한
    ring_inner: float = .0125          # 국소 웹 면을 고를 고리(구멍 중심에서, m)
    ring_outer: float = .019
    pattern_rmse_limit: float = .0015
    chord_tolerance: float = .003
    max_candidates: int = 14
    median_passes: int = 0             # 후보 찾기 전 깊이 중앙값 거르기(5×5) 횟수. 2면 잡음 1–2 mm에서 후보를 살리지만 잡음 0에서 중심 0.03 → 0.13 mm로 나빠짐(합성 시험)
